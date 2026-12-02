# AMR-POLEBOT Starter Plugin Package Template

Copy this folder into `AMR-POLEBOT-/src/<your_pkg_name>/` to build a standalone ROS 2 package for **Motion Control**, **Path Planning**, **Obstacle Avoidance**, or **SLAM** without modifying the core AMR Brain!

## 5-Step Quick Start
1. **Copy & remove `COLCON_IGNORE`:**
   ```bash
   cp -r templates/polebot_plugin_template src/polebot_mpc_controller
   rm src/polebot_mpc_controller/COLCON_IGNORE
   ```
2. **Rename package references** from `polebot_plugin_template` to `polebot_mpc_controller` in:
   - `package.xml`, `setup.py`, `setup.cfg`, `resource/<your_pkg_name>`, `launch/plugin.launch.py`, and the Python folder name.
3. **Implement your algorithm** inside `compute_control()` (keep `/safety/estop` and velocity clamping intact!).
4. **Build only your new package:**
   ```bash
   colcon build --packages-select polebot_mpc_controller --symlink-install
   source install/setup.bash
   ```
5. **Register as a Lego drop-in:**
   ```bash
   cp src/polebot_mpc_controller/plugin_manifest.yaml \
      src/polebot_bringup/config/plugins.d/mpc_controller.yaml
   # Edit `id` and `package` inside mpc_controller.yaml, then verify:
   ros2 run polebot_bringup plugin_manager.py list
   ```

See full tutorial in `docs/04_HOW_TO_MAKE_A_PLUGIN_PACKAGE.md`.
