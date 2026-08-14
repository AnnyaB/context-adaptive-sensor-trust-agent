#!/usr/bin/env python3
"""Build the Webots demo from Cyberbotics' official R2025a complete apartment world."""

from __future__ import annotations

import hashlib
import os
import urllib.request
from pathlib import Path

WORLD_RELATIVE_PATH = Path(
    "projects/samples/environments/indoor/worlds/complete_apartment.wbt"
)
OUTPUT_PATH = Path(__file__).resolve().parent / "worlds" / "sensor_trust_complete_apartment.wbt"
CACHE_PATH = Path(__file__).resolve().parent / ".cache" / "complete_apartment.wbt"
OFFICIAL_WORLD_URL = (
    "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/"
    "projects/samples/environments/indoor/worlds/complete_apartment.wbt"
)
# Git blob SHA from Cyberbotics/webots tag R2025a. This pins the exact upstream world.
OFFICIAL_WORLD_GIT_BLOB_SHA1 = "cd6c5e34a1ff5a35cc3d2e4de987f488d189acf9"

TASK_NODES = r'''

# -----------------------------------------------------------------------------
# LEC AI assessment task station. The apartment above is Cyberbotics' official
# R2025a complete_apartment.wbt; only the nodes below are added by this project.
# -----------------------------------------------------------------------------
DEF TASK_LIGHT PointLight {
  attenuation 0 0 1
  color 1 0.94 0.84
  intensity 1.2
  location -8.58 -4.15 2.15
  radius 4.5
  castShadows FALSE
}

# Thin visual pad makes the manipulation station obvious in the apartment view.
Pose {
  translation -8.72 -4.15 0.008
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 0.08 0.42 0.52
        roughness 0.82
        metalness 0
      }
      geometry Box { size 2.55 2.15 0.012 }
    }
  ]
}

# Compact household task table positioned in an open main-living-room region.
DEF TASK_TABLE Solid {
  translation -8.45 -4.15 0.36
  name "sensor arbitration task table"
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 0.88 0.79 0.64
        roughness 0.72
        metalness 0
      }
      geometry Box { size 1.30 1.08 0.70 }
    }
    Transform {
      translation 0 0 0.375
      children [
        Shape {
          appearance PBRAppearance {
            baseColor 0.08 0.10 0.12
            roughness 0.35
            metalness 0.08
          }
          geometry Box { size 1.42 1.18 0.05 }
        }
      ]
    }
  ]
  # Collision surface matches the visible countertop at z=0.76 exactly.
  boundingObject Group {
    children [
      Box { size 1.30 1.08 0.70 }
      Transform {
        translation 0 0 0.375
        children [ Box { size 1.42 1.18 0.05 } ]
      }
    ]
  }
}

# Self-contained household service manipulator. Native Webots nodes keep the
# simulation deterministic and remove external robot-asset/network failure modes.
DEF HOUSEHOLD_ROBOT Robot {
  translation -9.50 -4.15 0.09
  name "HomeAssist household manipulator"
  controller "sensor_trust_demo"
  supervisor TRUE
  synchronization TRUE
  children [
    Shape {
      appearance PBRAppearance {
        baseColor 0.10 0.18 0.27
        roughness 0.40
        metalness 0.18
      }
      geometry Cylinder { radius 0.27 height 0.18 }
    }
    Transform {
      translation 0 0 0.38
      children [
        Shape {
          appearance PBRAppearance {
            baseColor 0.91 0.93 0.95
            roughness 0.34
            metalness 0.04
          }
          geometry Box { size 0.32 0.30 0.62 }
        }
      ]
    }
    Transform {
      translation 0 0 0.98
      children [
        Shape {
          appearance PBRAppearance {
            baseColor 0.08 0.14 0.21
            roughness 0.30
            metalness 0.18
          }
          geometry Box { size 0.30 0.24 0.18 }
        }
        Transform {
          translation 0.17 0 0
          children [
            Shape {
              appearance PBRAppearance { baseColor 0.03 0.05 0.08 roughness 0.22 metalness 0.18 }
              geometry Box { size 0.055 0.13 0.085 }
            }
            Transform {
              translation 0.031 0 0
              rotation 0 1 0 1.5708
              children [
                Shape {
                  appearance PBRAppearance { baseColor 0.10 0.55 0.90 roughness 0.15 metalness 0.05 }
                  geometry Cylinder { radius 0.025 height 0.012 subdivision 20 }
                }
              ]
            }
          ]
        }
      ]
    }
    Transform {
      translation 0 0.235 0.10
      rotation 1 0 0 1.5708
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.045 0.05 0.06 roughness 0.9 }
          geometry Cylinder { radius 0.095 height 0.055 }
        }
      ]
    }
    Transform {
      translation 0 -0.235 0.10
      rotation 1 0 0 1.5708
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.045 0.05 0.06 roughness 0.9 }
          geometry Cylinder { radius 0.095 height 0.055 }
        }
      ]
    }
    HingeJoint {
      jointParameters HingeJointParameters {
        axis 0 0 1
        anchor 0 0 0.73
      }
      device [
        RotationalMotor {
          name "base_yaw"
          maxVelocity 1.8
          minPosition -2.4
          maxPosition 2.4
          maxTorque 80
        }
        PositionSensor { name "base_yaw_sensor" }
      ]
      endPoint Solid {
        translation 0 0 0.73
        name "shoulder turret"
        children [
          Shape {
            appearance PBRAppearance { baseColor 0.10 0.62 0.70 roughness 0.35 metalness 0.12 }
            geometry Cylinder { radius 0.105 height 0.16 }
          }
          HingeJoint {
            jointParameters HingeJointParameters {
              axis 0 1 0
              anchor 0 0 0
            }
            device [
              RotationalMotor {
                name "shoulder_pitch"
                maxVelocity 1.7
                minPosition -1.8
                maxPosition 1.8
                maxTorque 90
              }
              PositionSensor { name "shoulder_pitch_sensor" }
            ]
            endPoint Solid {
              name "upper arm"
              children [
                Transform {
                  translation 0.225 0 0
                  children [
                    Shape {
                      appearance PBRAppearance { baseColor 0.87 0.89 0.91 roughness 0.34 metalness 0.08 }
                      geometry Box { size 0.45 0.115 0.115 }
                    }
                  ]
                }
                HingeJoint {
                  jointParameters HingeJointParameters {
                    axis 0 1 0
                    anchor 0.45 0 0
                  }
                  device [
                    RotationalMotor {
                      name "elbow_pitch"
                      maxVelocity 1.9
                      minPosition -2.2
                      maxPosition 2.2
                      maxTorque 70
                    }
                    PositionSensor { name "elbow_pitch_sensor" }
                  ]
                  endPoint Solid {
                    translation 0.45 0 0
                    name "forearm"
                    children [
                      Transform {
                        translation 0.19 0 0
                        children [
                          Shape {
                            appearance PBRAppearance { baseColor 0.14 0.21 0.28 roughness 0.35 metalness 0.14 }
                            geometry Box { size 0.38 0.095 0.095 }
                          }
                        ]
                      }
                      HingeJoint {
                        jointParameters HingeJointParameters {
                          axis 0 1 0
                          anchor 0.38 0 0
                        }
                        device [
                          RotationalMotor {
                            name "wrist_pitch"
                            maxVelocity 2.2
                            minPosition -2.2
                            maxPosition 2.2
                            maxTorque 35
                          }
                          PositionSensor { name "wrist_pitch_sensor" }
                        ]
                        endPoint Solid {
                          translation 0.38 0 0
                          name "wrist"
                          children [
                            Transform {
                              translation 0.10 0 0
                              children [
                                Shape {
                                  appearance PBRAppearance { baseColor 0.10 0.62 0.70 roughness 0.30 metalness 0.18 }
                                  geometry Box { size 0.20 0.12 0.12 }
                                }
                              ]
                            }
                            Transform {
                              translation 0.20 0.075 0
                              children [
                                Shape {
                                  appearance PBRAppearance { baseColor 0.70 0.73 0.77 roughness 0.30 metalness 0.55 }
                                  geometry Box { size 0.18 0.025 0.045 }
                                }
                              ]
                            }
                            Transform {
                              translation 0.20 -0.075 0
                              children [
                                Shape {
                                  appearance PBRAppearance { baseColor 0.70 0.73 0.77 roughness 0.30 metalness 0.55 }
                                  geometry Box { size 0.18 0.025 0.045 }
                                }
                              ]
                            }
                            DEF PICKER VacuumGripper {
                              translation 0.215 0 0
                              name "vacuum gripper"
                              contactPoints 1
                              tensileStrength -1
                              shearStrength -1
                              children [
                                Shape {
                                  appearance PBRAppearance { baseColor 0.06 0.07 0.08 roughness 0.55 metalness 0.10 }
                                  geometry Cylinder { radius 0.045 height 0.035 }
                                }
                              ]
                              boundingObject Sphere { radius 0.040 }
                              physics Physics { density -1 mass 0.08 }
                            }
                          ]
                          boundingObject Box { size 0.20 0.12 0.12 }
                          physics Physics { density -1 mass 0.35 }
                        }
                      }
                    ]
                    boundingObject Box { size 0.38 0.095 0.095 }
                    physics Physics { density -1 mass 1.0 }
                  }
                }
              ]
              boundingObject Box { size 0.45 0.115 0.115 }
              physics Physics { density -1 mass 1.35 }
            }
          }
        ]
        boundingObject Cylinder { radius 0.105 height 0.16 }
        physics Physics { density -1 mass 1.1 }
      }
    }
  ]
}

# Open green destination tray.  A LIFT decision is not just animated upward:
# the gripper transfers the selected object here and releases it under Webots physics.
DEF SAFE_BIN Solid {
  translation -8.92 -4.38 0.76
  name "safe-lift destination bin"
  children [
    Transform {
      translation 0 0 0.025
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.13 0.62 0.35 roughness 0.68 metalness 0 }
          geometry Box { size 0.44 0.44 0.05 }
        }
      ]
    }
    Transform {
      translation 0.21 0 0.045
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.10 0.48 0.28 roughness 0.72 metalness 0 }
          geometry Box { size 0.025 0.44 0.09 }
        }
      ]
    }
    Transform {
      translation -0.21 0 0.045
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.10 0.48 0.28 roughness 0.72 metalness 0 }
          geometry Box { size 0.025 0.44 0.09 }
        }
      ]
    }
    Transform {
      translation 0 0.21 0.045
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.10 0.48 0.28 roughness 0.72 metalness 0 }
          geometry Box { size 0.44 0.025 0.09 }
        }
      ]
    }
    Transform {
      translation 0 -0.21 0.045
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.10 0.48 0.28 roughness 0.72 metalness 0 }
          geometry Box { size 0.44 0.025 0.09 }
        }
      ]
    }
  ]
  # The collision geometry includes the floor and all four tray walls.
  boundingObject Group {
    children [
      Transform { translation 0 0 0.025 children [ Box { size 0.44 0.44 0.05 } ] }
      Transform { translation 0.21 0 0.045 children [ Box { size 0.025 0.44 0.09 } ] }
      Transform { translation -0.21 0 0.045 children [ Box { size 0.025 0.44 0.09 } ] }
      Transform { translation 0 0.21 0.045 children [ Box { size 0.44 0.025 0.09 } ] }
      Transform { translation 0 -0.21 0.045 children [ Box { size 0.44 0.025 0.09 } ] }
    ]
  }
}

# Scenario 1 object: a transparent household storage box.
DEF TARGET_BOX Solid {
  translation -8.90 -4.00 0.87
  name "assessment transparent storage box"
  children [
    Shape {
      appearance DEF TARGET_BOX_APPEARANCE PBRAppearance {
        baseColor 0.56 0.84 0.94
        roughness 0.20
        metalness 0.02
        transparency 0.48
      }
      geometry Box { size 0.18 0.16 0.22 }
    }
    Transform {
      translation 0 0 0.125
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.14 0.34 0.52 roughness 0.42 metalness 0.08 }
          geometry Box { size 0.20 0.18 0.028 }
        }
      ]
    }
  ]
  boundingObject Box { size 0.18 0.16 0.22 }
  physics Physics { density -1 mass 0.42 }
}

# Scenario 2 object: an opaque ceramic jar.  It is physically liftable, but the
# agent must refuse when the high-trust vision source judges the lift unsafe.
DEF TARGET_JAR Solid {
  translation -8.08 -4.15 0.87
  name "assessment opaque ceramic jar"
  children [
    Shape {
      appearance PBRAppearance { baseColor 0.86 0.45 0.16 roughness 0.34 metalness 0 }
      geometry Cylinder { radius 0.080 height 0.22 subdivision 28 }
    }
    Transform {
      translation 0 0 0.125
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.20 0.22 0.24 roughness 0.42 metalness 0.12 }
          geometry Cylinder { radius 0.065 height 0.028 subdivision 28 }
        }
      ]
    }
  ]
  boundingObject Cylinder { radius 0.080 height 0.22 }
  physics Physics { density -1 mass 0.80 }
}

# Scenario 3 object: an apple-shaped household item.  Its visual geometry is
# round, but the conservative cylindrical collision proxy keeps an untouched
# no-lift object from rolling off the table due to numerical noise.
DEF TARGET_APPLE Solid {
  translation -8.08 -4.42 0.832
  name "assessment apple"
  children [
    Shape {
      appearance PBRAppearance { baseColor 0.72 0.08 0.08 roughness 0.46 metalness 0 }
      geometry Sphere { radius 0.072 subdivision 3 }
    }
    Transform {
      translation 0 0 0.082
      children [
        Shape {
          appearance PBRAppearance { baseColor 0.20 0.10 0.04 roughness 0.75 metalness 0 }
          geometry Cylinder { radius 0.008 height 0.045 subdivision 12 }
        }
      ]
    }
  ]
  boundingObject Cylinder { radius 0.055 height 0.144 }
  physics Physics { density -1 mass 0.16 }
}
'''


def candidate_webots_homes() -> list[Path]:
    homes: list[Path] = []
    if os.environ.get("WEBOTS_HOME"):
        homes.append(Path(os.environ["WEBOTS_HOME"]).expanduser())
    homes.extend(
        [
            # Official R2025a macOS DMG layout: projects live directly under Contents.
            Path.home() / "Applications/Webots.app/Contents",
            Path("/Applications/Webots.app/Contents"),
            # Keep Resources candidates for installations that use that layout.
            Path.home() / "Applications/Webots.app/Contents/Resources",
            Path("/Applications/Webots.app/Contents/Resources"),
            Path("/usr/local/webots"),
            Path("/usr/share/webots"),
        ]
    )
    return homes


def _git_blob_sha1(data: bytes) -> str:
    header = f"blob {len(data)}\0".encode("ascii")
    return hashlib.sha1(header + data).hexdigest()


def _validate_official_world(data: bytes) -> None:
    if _git_blob_sha1(data) != OFFICIAL_WORLD_GIT_BLOB_SHA1:
        raise ValueError("downloaded complete_apartment.wbt does not match pinned Webots R2025a source")
    text = data.decode("utf-8")
    if not text.startswith("#VRML_SIM R2025a utf8") or "Complete apartment including two bedrooms" not in text:
        raise ValueError("downloaded file is not the expected Webots R2025a complete apartment")


def download_official_world(cache_path: Path = CACHE_PATH) -> Path:
    request = urllib.request.Request(OFFICIAL_WORLD_URL, headers={"User-Agent": "sensor-trust-agent/1.0"})
    with urllib.request.urlopen(request, timeout=30) as response:
        data = response.read()
    _validate_official_world(data)
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    cache_path.write_bytes(data)
    return cache_path


def locate_official_world() -> Path:
    for home in candidate_webots_homes():
        candidate = home / WORLD_RELATIVE_PATH
        if candidate.is_file():
            return candidate

    if CACHE_PATH.is_file():
        data = CACHE_PATH.read_bytes()
        try:
            _validate_official_world(data)
            return CACHE_PATH
        except ValueError:
            CACHE_PATH.unlink()

    return download_official_world()



def _strip_top_level_node(source: str, node_type: str) -> str:
    """Remove top-level instances whose embedded rendering devices create UI overlays.

    The complete apartment contains a Laptop and Television. Their PROTOs expose
    Display devices, whose cyan overlay panes obscure the task during recording.
    Only those two decorative instances are removed; the apartment geometry remains
    otherwise identical to the official Cyberbotics sample.
    """
    needle = f"\n{node_type} {{"
    while True:
        start = source.find(needle)
        if start < 0:
            return source
        brace = source.find("{", start)
        depth = 0
        i = brace
        while i < len(source):
            ch = source[i]
            if ch == "{":
                depth += 1
            elif ch == "}":
                depth -= 1
                if depth == 0:
                    end = i + 1
                    if end < len(source) and source[end] == "\n":
                        end += 1
                    source = source[:start] + "\n" + source[end:]
                    break
            i += 1
        else:
            raise ValueError(f"unterminated {node_type} node in apartment world")


def patch_world(source: str) -> str:
    if not source.startswith("#VRML_SIM R2025a utf8"):
        raise ValueError("expected the Webots R2025a complete apartment world")
    if "Complete apartment including two bedrooms" not in source:
        raise ValueError("source does not look like Cyberbotics complete_apartment.wbt")
    if "DEF HOUSEHOLD_ROBOT Robot" in source:
        raise ValueError("task nodes already present")
    if "Viewpoint {" not in source:
        raise ValueError("official apartment world has no Viewpoint node")

    source = source.replace("Viewpoint {", "DEF DEMO_VIEWPOINT Viewpoint {", 1)
    source = _strip_top_level_node(source, "Laptop")
    source = _strip_top_level_node(source, "Television")
    source = source.replace(
        'title "Complete apartment including two bedrooms, one bathroom, one restroom, stairs and a balcony"',
        'title "LEC AI Context-Adaptive Sensor Trust - Household Lift Demo"',
        1,
    )
    return source.rstrip() + TASK_NODES + "\n"


def build_world(source_path: Path | None = None, output_path: Path = OUTPUT_PATH) -> Path:
    source_path = source_path or locate_official_world()
    source = source_path.read_text(encoding="utf-8")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(patch_world(source), encoding="utf-8")
    return output_path


def main() -> None:
    source = locate_official_world()
    output = build_world(source)
    provenance = "pinned Cyberbotics R2025a download" if source.resolve() == CACHE_PATH.resolve() else "installed Webots"
    print(f"source: {source}")
    print(f"wrote:  {output}")
    print(f"base:   Cyberbotics Webots R2025a complete_apartment.wbt ({provenance})")


if __name__ == "__main__":
    main()
