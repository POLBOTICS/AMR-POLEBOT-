# Drop-In Modular Plugin Directory (`plugins.d/`)

Place your standalone ROS 2 algorithm plugin manifest (`<your_method>.yaml`) in this directory to register it with **AMR-POLEBOT** without modifying any core file!

## How It Works
1. Build your algorithm as a standalone ROS 2 package inside `AMR-POLEBOT-/src/<your_package>/` (copy `templates/polebot_plugin_template/` as a starting point).
2. Copy `example_plugin.yaml.sample` to `<your_method>.yaml` inside this folder and edit the fields (`id`, `category`, `package`, `launch_file`).
3. Verify your plugin is discovered:
   ```bash
   ros2 run polebot_bringup plugin_manager.py list
   ```
4. Activate via CLI or REST API (`POST /api/plugins/activate`):
   ```bash
   ros2 run polebot_bringup plugin_manager.py activate motion_control <your_id>
   ```
5. To remove your experiment cleanly, just delete `<your_method>.yaml` (or run `plugin_manager.py reset`) — the Core AMR Brain stays 100% untouched.

> **Important:** Files ending with `.sample` are ignored by the loader. Only `*.yaml` / `*.yml` files are loaded.
