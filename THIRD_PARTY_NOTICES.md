# Third-Party Notices

## Cyberbotics Webots

The physical demonstration uses **Cyberbotics Webots R2025a** and derives the runtime scene from the installed `complete_apartment.wbt` sample environment.

Webots source code is distributed by Cyberbotics under the Apache License 2.0. Webots sample simulations and referenced PROTO/object assets can carry their own license headers or the Webots Assets license. The original terms supplied by Cyberbotics govern those components.

The repository does not vendor the complete Webots apartment world or the upstream Webots asset library. `webots/build_complete_apartment.py` locates the installed R2025a sample and injects the task-specific robot, objects, controller, lighting, and evaluation geometry at runtime.

The screenshots in `assets/` are result figures rendered from the Webots demonstration and include visual content from the Cyberbotics apartment environment. They do not relicense the underlying Cyberbotics assets.

Cyberbotics Webots: https://github.com/cyberbotics/webots
Webots R2025a assets documentation: https://cyberbotics.com/doc/guide/assets
