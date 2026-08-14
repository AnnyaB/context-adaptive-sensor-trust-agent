#!/usr/bin/env python3
"""Context-adaptive sensor arbitration agent for safe robot lifting."""

from __future__ import annotations

import argparse
import html
import json
import math
import statistics
import sys
import textwrap
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

# Explicit calibration parameters for the assessment replay.
# Fit or replace these values from measured robot outcomes when hardware logs are available.
MIN_TRUST_MARGIN = 0.08
MIN_SAFE_LIFT_TRUST = 0.55
NOISE_DECAY = 4.0
CONTEXT_LIGHT_DECAY = 3.0
MATERIAL_MISMATCH_WEIGHT = 0.25
RECENCY_DECAY = 0.92


@dataclass(frozen=True)
class Context:
    material: str
    lighting: float


@dataclass(frozen=True)
class SensorAssessment:
    name: str
    safe_probability: float
    predicts_safe: bool
    confidence: float
    noise: float
    stability: float
    contextual_history: float
    trust: float


@dataclass(frozen=True)
class Decision:
    scenario: str
    context: Context
    force: SensorAssessment
    vision: SensorAssessment
    disagreement: bool
    selected_source: str
    trust_margin: float
    action: str
    justification: str
    trace: tuple[str, ...]


def _probability(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be a number in [0, 1]")
    value = float(value)
    if not math.isfinite(value) or not 0.0 <= value <= 1.0:
        raise ValueError(f"{label} must be finite and in [0, 1]")
    return value


def _context(raw: dict[str, Any]) -> Context:
    material = raw.get("material")
    if not isinstance(material, str) or not material.strip():
        raise ValueError("context.material must be a non-empty string")
    return Context(material.strip().lower(), _probability(raw.get("lighting"), "context.lighting"))


def _contextual_history(history: list[dict[str, Any]], context: Context) -> float:
    """Beta-posterior mean from recent outcomes, weighted by context similarity."""
    success = 1.0
    evidence = 2.0  # Beta(1, 1) prior.
    for age, event in enumerate(history):
        if not isinstance(event, dict):
            raise ValueError("history entries must be objects")
        material = event.get("material")
        correct = event.get("correct")
        if not isinstance(material, str) or not isinstance(correct, bool):
            raise ValueError("history entries require string material and boolean correct")
        lighting = _probability(event.get("lighting"), "history.lighting")
        material_weight = 1.0 if material.strip().lower() == context.material else MATERIAL_MISMATCH_WEIGHT
        lighting_weight = math.exp(-CONTEXT_LIGHT_DECAY * abs(lighting - context.lighting))
        weight = material_weight * lighting_weight * (RECENCY_DECAY**age)
        evidence += weight
        if correct:
            success += weight
    return success / evidence



def query_sensor(sensors: dict[str, Any], name: str) -> dict[str, Any]:
    """Query one simulated sensor source through the same boundary a hardware adapter would use."""
    raw = sensors.get(name)
    if not isinstance(raw, dict):
        raise ValueError(f"{name} sensor entry must be an object")
    return raw

def assess_sensor(name: str, raw: dict[str, Any], context: Context) -> SensorAssessment:
    stream = raw.get("stream")
    history = raw.get("history")
    if not isinstance(stream, list) or len(stream) < 3:
        raise ValueError(f"{name}.stream requires at least 3 probability samples")
    if not isinstance(history, list):
        raise ValueError(f"{name}.history must be a list")

    samples = [_probability(v, f"{name}.stream") for v in stream]
    safe_probability = statistics.fmean(samples)
    noise = statistics.pstdev(samples)
    confidence = abs(safe_probability - 0.5) * 2.0
    stability = math.exp(-NOISE_DECAY * noise)
    contextual_history = _contextual_history(history, context)

    # Transparent, inspectable trust score: prior performance in similar contexts
    # × current decisiveness × temporal stability. It ranks source reliability
    # for the current decision.
    trust = contextual_history * (0.5 + 0.5 * confidence) * stability

    return SensorAssessment(
        name=name,
        safe_probability=safe_probability,
        predicts_safe=safe_probability >= 0.5,
        confidence=confidence,
        noise=noise,
        stability=stability,
        contextual_history=contextual_history,
        trust=trust,
    )


def run_scenario(raw: dict[str, Any]) -> Decision:
    """Execute the multi-step observe → query → arbitrate → act agent loop."""
    name = raw.get("name")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("scenario.name must be a non-empty string")
    context_raw = raw.get("context")
    sensors = raw.get("sensors")
    if not isinstance(context_raw, dict) or not isinstance(sensors, dict):
        raise ValueError("scenario requires context and sensors objects")
    if set(sensors) != {"force", "vision"}:
        raise ValueError("sensors must contain exactly 'force' and 'vision'")

    context = _context(context_raw)
    trace = [
        f"OBSERVE context material={context.material}, lighting={context.lighting:.2f}",
        "QUERY force sensor",
    ]
    force = assess_sensor("force", query_sensor(sensors, "force"), context)
    trace.append(
        f"FORCE p_safe={force.safe_probability:.3f}, confidence={force.confidence:.3f}, "
        f"noise={force.noise:.3f}, stability={force.stability:.3f}, "
        f"context_history={force.contextual_history:.3f}, trust={force.trust:.3f}"
    )
    trace.append("QUERY vision sensor")
    vision = assess_sensor("vision", query_sensor(sensors, "vision"), context)
    trace.append(
        f"VISION p_safe={vision.safe_probability:.3f}, confidence={vision.confidence:.3f}, "
        f"noise={vision.noise:.3f}, stability={vision.stability:.3f}, "
        f"context_history={vision.contextual_history:.3f}, trust={vision.trust:.3f}"
    )

    disagreement = force.predicts_safe != vision.predicts_safe
    trace.append(f"DETECT disagreement={str(disagreement).lower()}")

    if not disagreement:
        selected = "agreement"
        margin = abs(force.trust - vision.trust)
        if not force.predicts_safe:
            action = "NO_LIFT"
            gate = "agreement_prediction=UNSAFE, action=NO_LIFT"
            justification = (
                f"Both independent sensors agree on NO_LIFT under material={context.material}, "
                f"lighting={context.lighting:.0%}; no conflict arbitration is required. "
                f"Force trust={force.trust:.3f}, vision trust={vision.trust:.3f}."
            )
        else:
            best_trust = max(force.trust, vision.trust)
            if best_trust >= MIN_SAFE_LIFT_TRUST:
                action = "LIFT"
                gate = (
                    f"agreement_prediction=SAFE, best_trust={best_trust:.3f} >= "
                    f"lift_threshold={MIN_SAFE_LIFT_TRUST:.2f}, action=LIFT"
                )
                justification = (
                    f"Both independent sensors agree on SAFE under material={context.material}, "
                    f"lighting={context.lighting:.0%}, and the stronger evidence clears the "
                    f"{MIN_SAFE_LIFT_TRUST:.2f} lift threshold "
                    f"(force={force.trust:.3f}, vision={vision.trust:.3f})."
                )
            else:
                action = "NO_LIFT"
                gate = (
                    f"agreement_prediction=SAFE, best_trust={best_trust:.3f} < "
                    f"lift_threshold={MIN_SAFE_LIFT_TRUST:.2f}, action=NO_LIFT"
                )
                justification = (
                    f"Both sensors predict SAFE under material={context.material}, lighting={context.lighting:.0%}, "
                    f"but neither trust score clears the {MIN_SAFE_LIFT_TRUST:.2f} lift threshold "
                    f"(force={force.trust:.3f}, vision={vision.trust:.3f})."
                )
    else:
        winner, loser = (force, vision) if force.trust >= vision.trust else (vision, force)
        margin = winner.trust - loser.trust
        if margin < MIN_TRUST_MARGIN:
            selected = "none"
            action = "NO_LIFT"
            gate = "resolution=UNRESOLVED, action=NO_LIFT"
            justification = (
                f"Conflict remains unresolved: trust margin {margin:.3f} is below the "
                f"{MIN_TRUST_MARGIN:.2f} discrimination threshold. The agent abstains from "
                "a potentially unsafe lift."
            )
        else:
            selected = winner.name
            if not winner.predicts_safe:
                action = "NO_LIFT"
                gate = f"selected_prediction=UNSAFE, selected_trust={winner.trust:.3f}, action=NO_LIFT"
                justification = (
                    f"{winner.name.capitalize()} wins under material={context.material}, "
                    f"lighting={context.lighting:.0%} because context-matched recent "
                    f"history ({winner.contextual_history:.3f}), confidence ({winner.confidence:.3f}), "
                    f"and stream stability ({winner.stability:.3f}) produce trust={winner.trust:.3f}, exceeding "
                    f"{loser.name} trust={loser.trust:.3f} by {margin:.3f}."
                )
            elif winner.trust < MIN_SAFE_LIFT_TRUST:
                action = "NO_LIFT"
                gate = (
                    f"selected_prediction=SAFE, selected_trust={winner.trust:.3f} < "
                    f"lift_threshold={MIN_SAFE_LIFT_TRUST:.2f}, action=NO_LIFT"
                )
                justification = (
                    f"{winner.name.capitalize()} is the more reliable source under "
                    f"material={context.material}, lighting={context.lighting:.0%} "
                    f"(trust={winner.trust:.3f} vs {loser.trust:.3f}), but its SAFE evidence "
                    f"does not reach the {MIN_SAFE_LIFT_TRUST:.2f} lift threshold."
                )
            else:
                action = "LIFT"
                gate = (
                    f"selected_prediction=SAFE, selected_trust={winner.trust:.3f} >= "
                    f"lift_threshold={MIN_SAFE_LIFT_TRUST:.2f}, action=LIFT"
                )
                justification = (
                    f"{winner.name.capitalize()} wins under material={context.material}, "
                    f"lighting={context.lighting:.0%} because context-matched recent "
                    f"history ({winner.contextual_history:.3f}), confidence ({winner.confidence:.3f}), "
                    f"and stream stability ({winner.stability:.3f}) produce trust={winner.trust:.3f}, exceeding "
                    f"{loser.name} trust={loser.trust:.3f} by {margin:.3f}."
                )

    trace.append(f"ARBITRATE selected_source={selected}, margin={margin:.3f}")
    trace.append(f"GATE {gate}")
    trace.append(f"ACT {action}")
    trace.append(f"JUSTIFY {justification}")

    return Decision(
        scenario=name.strip(),
        context=context,
        force=force,
        vision=vision,
        disagreement=disagreement,
        selected_source=selected,
        trust_margin=margin,
        action=action,
        justification=justification,
        trace=tuple(trace),
    )


def load_scenarios(path: Path) -> list[dict[str, Any]]:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"cannot load {path}: {exc}") from exc
    if not isinstance(data, list) or not data:
        raise ValueError("scenario file must contain a non-empty JSON array")
    return data


def _bar(value: float, width: int = 20) -> str:
    filled = round(max(0.0, min(1.0, value)) * width)
    return "█" * filled + "░" * (width - filled)


def render_terminal(decision: Decision) -> str:
    width = 76

    def row(text: str = "") -> str:
        return f"│ {text[: width - 2]:<{width - 2}} │"

    rule = "├" + "─" * width + "┤"
    lines = [
        "╭" + "─" * width + "╮",
        row(decision.scenario),
        rule,
        row(
            f"CONTEXT  material={decision.context.material}  "
            f"lighting={decision.context.lighting:.0%}"
        ),
    ]
    for sensor in (decision.force, decision.vision):
        verdict = "SAFE" if sensor.predicts_safe else "UNSAFE"
        lines += [
            rule,
            row(
                f"{sensor.name.upper():<8} {verdict:<6} p_safe={sensor.safe_probability:.3f}  "
                f"noise={sensor.noise:.3f}"
            ),
            row(f"  confidence       {_bar(sensor.confidence)} {sensor.confidence:.3f}"),
            row(
                f"  context history  {_bar(sensor.contextual_history)} "
                f"{sensor.contextual_history:.3f}"
            ),
            row(f"  stream stability {_bar(sensor.stability)} {sensor.stability:.3f}"),
            row(f"  TRUST            {_bar(sensor.trust)} {sensor.trust:.3f}"),
        ]
    lines += [
        rule,
        row(
            f"CONFLICT {'YES' if decision.disagreement else 'NO':<3}   "
            f"selected={decision.selected_source:<9} margin={decision.trust_margin:.3f}"
        ),
        row(f"ACTION   {decision.action}"),
        rule,
    ]
    for chunk in textwrap.wrap(decision.justification, width=69) or [""]:
        lines.append(row(f"WHY  {chunk}"))
    lines.append("╰" + "─" * width + "╯")
    return "\n".join(lines)


def _decision_json(decision: Decision) -> dict[str, Any]:
    data = asdict(decision)
    data["trace"] = list(decision.trace)
    return data


def write_html(decisions: list[Decision], path: Path) -> None:
    def meter(value: float) -> str:
        pct = max(0.0, min(100.0, value * 100.0))
        return f'<div class="meter"><i style="width:{pct:.1f}%"></i></div><b>{value:.3f}</b>'

    cards = []
    for d in decisions:
        sensor_cards = []
        for s in (d.force, d.vision):
            verdict = "SAFE" if s.predicts_safe else "UNSAFE"
            sensor_cards.append(
                f"""
                <section class="sensor">
                  <div class="sensor-title"><span>{html.escape(s.name.upper())}</span><em class="{verdict.lower()}">{verdict}</em></div>
                  <div class="kv"><span>safe probability</span><strong>{s.safe_probability:.3f}</strong></div>
                  <div class="metric"><span>confidence</span>{meter(s.confidence)}</div>
                  <div class="metric"><span>context history</span>{meter(s.contextual_history)}</div>
                  <div class="metric"><span>stream stability</span>{meter(s.stability)}</div>
                  <div class="metric trust"><span>trust</span>{meter(s.trust)}</div>
                </section>"""
            )
        action_class = "lift" if d.action == "LIFT" else "no-lift"
        cards.append(
            f"""
            <article class="scenario">
              <header>
                <div><small>SCENARIO</small><h2>{html.escape(d.scenario)}</h2></div>
                <div class="action {action_class}">{d.action}</div>
              </header>
              <div class="context"><span>material <b>{html.escape(d.context.material)}</b></span><span>lighting <b>{d.context.lighting:.0%}</b></span><span>conflict <b>{'YES' if d.disagreement else 'NO'}</b></span></div>
              <div class="sensors">{''.join(sensor_cards)}</div>
              <div class="resolution"><span>SELECTED <b>{html.escape(d.selected_source.upper())}</b></span><span>MARGIN <b>{d.trust_margin:.3f}</b></span></div>
              <p>{html.escape(d.justification)}</p>
            </article>"""
        )

    document = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sensor Trust Agent — Decision Report</title>
<style>
:root{{--bg:#090d14;--panel:#101722;--line:#273244;--text:#e8eef7;--muted:#91a0b5;--cyan:#4fd1c5;--amber:#f6c85f;--red:#ff6b6b;--green:#6ee7a8}}
*{{box-sizing:border-box}} body{{margin:0;background:radial-gradient(circle at top,#142033 0,#090d14 42%);color:var(--text);font:15px/1.5 Inter,ui-sans-serif,system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}}
main{{width:min(1120px,calc(100% - 32px));margin:42px auto 80px}} .hero{{display:flex;justify-content:space-between;align-items:end;gap:24px;margin-bottom:24px}} h1{{font-size:clamp(30px,5vw,54px);line-height:1;margin:6px 0 8px;letter-spacing:-.04em}} .eyebrow,small{{color:var(--cyan);font-weight:800;letter-spacing:.16em}} .hero p{{color:var(--muted);max-width:650px;margin:0}} .badge{{border:1px solid var(--line);background:#0d1520;padding:10px 14px;border-radius:999px;color:var(--muted);white-space:nowrap}}
.grid{{display:grid;gap:18px}} .scenario{{border:1px solid var(--line);border-radius:20px;background:linear-gradient(180deg,rgba(18,27,40,.98),rgba(12,18,28,.98));padding:22px;box-shadow:0 18px 50px rgba(0,0,0,.24)}} header{{display:flex;align-items:center;justify-content:space-between;gap:20px}} h2{{margin:2px 0 0;font-size:24px;letter-spacing:-.02em}} .action{{font-weight:900;letter-spacing:.08em;padding:10px 16px;border-radius:12px;border:1px solid}} .lift{{color:var(--green);background:rgba(110,231,168,.08);border-color:rgba(110,231,168,.35)}} .no-lift{{color:var(--red);background:rgba(255,107,107,.08);border-color:rgba(255,107,107,.35)}}
.context,.resolution{{display:flex;gap:10px;flex-wrap:wrap;margin:18px 0}} .context span,.resolution span{{border:1px solid var(--line);background:#0b111a;border-radius:10px;padding:8px 10px;color:var(--muted)}} .context b,.resolution b{{color:var(--text);margin-left:4px}} .sensors{{display:grid;grid-template-columns:1fr 1fr;gap:14px}} .sensor{{border:1px solid var(--line);border-radius:14px;padding:16px;background:#0b111a}} .sensor-title,.kv,.metric{{display:flex;align-items:center;justify-content:space-between;gap:14px}} .sensor-title span{{font-weight:900;letter-spacing:.12em}} .sensor-title em{{font-style:normal;font-weight:850;font-size:12px;border-radius:999px;padding:4px 8px}} .safe{{color:var(--green);background:rgba(110,231,168,.09)}} .unsafe{{color:var(--red);background:rgba(255,107,107,.09)}} .kv{{color:var(--muted);margin:15px 0 12px}} .kv strong{{color:var(--text)}} .metric{{display:grid;grid-template-columns:128px 1fr 46px;margin:10px 0;color:var(--muted);font-size:13px}} .metric b{{color:var(--text);text-align:right}} .meter{{height:7px;background:#202a39;border-radius:999px;overflow:hidden}} .meter i{{display:block;height:100%;background:linear-gradient(90deg,var(--cyan),#77a7ff);border-radius:999px}} .trust .meter i{{background:linear-gradient(90deg,var(--amber),var(--cyan))}} .scenario p{{margin:0;color:#c4cfde;max-width:940px}} footer{{color:var(--muted);margin-top:20px;font-size:13px}}
@media(max-width:760px){{.hero{{display:block}}.badge{{display:inline-block;margin-top:15px}}.sensors{{grid-template-columns:1fr}}.metric{{grid-template-columns:112px 1fr 42px}}}}
</style></head><body><main>
<div class="hero"><div><div class="eyebrow">CONTEXT-ADAPTIVE ARBITRATION</div><h1>Sensor Trust Agent</h1><p>Independent force and vision streams are queried, checked for disagreement, scored against current context and recent evidence, then converted into an auditable robot action.</p></div><div class="badge">zero runtime dependencies</div></div>
<div class="grid">{''.join(cards)}</div>
<footer>Generated locally by <code>python agent.py --html report.html</code>. Trust is an inspectable arbitration score composed from context-matched history, current decisiveness, and temporal stability.</footer>
</main></body></html>"""
    path.write_text(document, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenarios", type=Path, default=Path(__file__).with_name("scenarios.json"))
    parser.add_argument("--scenario", type=int, help="run one scenario by 1-based index")
    parser.add_argument("--json", action="store_true", help="emit machine-readable decisions")
    parser.add_argument("--trace", action="store_true", help="print the full step-by-step agent trace")
    parser.add_argument("--html", type=Path, help="write a self-contained visual decision report")
    args = parser.parse_args()

    try:
        scenarios = load_scenarios(args.scenarios)
        if args.scenario is not None:
            if not 1 <= args.scenario <= len(scenarios):
                raise ValueError(f"--scenario must be between 1 and {len(scenarios)}")
            scenarios = [scenarios[args.scenario - 1]]
        decisions = [run_scenario(s) for s in scenarios]
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    if args.json:
        print(json.dumps([_decision_json(d) for d in decisions], indent=2))
    else:
        for decision in decisions:
            print(render_terminal(decision))
            if args.trace:
                print("\nTRACE")
                for i, step in enumerate(decision.trace, 1):
                    print(f"  {i}. {step}")
            print()

    if args.html:
        try:
            write_html(decisions, args.html)
        except OSError as exc:
            print(f"error: cannot write {args.html}: {exc}", file=sys.stderr)
            return 2
        print(f"wrote {args.html}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
