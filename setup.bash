# Source this file in each terminal.
CELL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
d="$CELL_ROOT/.deps"
p="$d/opt/ros/jazzy"
if [[ -d "$p" ]]; then
  export CELL_VENDOR="$p"
  export CELL_ROOT
  export AMENT_PREFIX_PATH="$p:$AMENT_PREFIX_PATH"
  export PATH="$p/bin:$d/usr/bin:$PATH"
  export PYTHONPATH="$p/lib/python3.12/site-packages:$p/local/lib/python3.12/dist-packages:$d/usr/lib/python3/dist-packages:$PYTHONPATH"
  export LD_LIBRARY_PATH="$p/lib/x86_64-linux-gnu:$p/lib:$d/usr/lib/x86_64-linux-gnu:$d/usr/lib:$LD_LIBRARY_PATH"
  export RUBYLIB="$d/usr/lib/ruby/3.2.0:$d/usr/lib/x86_64-linux-gnu/ruby/3.2.0"
  export RUBYOPT=-rrubygems
  export QML2_IMPORT_PATH="$d/usr/lib/x86_64-linux-gnu/qt5/qml:$QML2_IMPORT_PATH"
  for path in "$p"/opt/*; do
    export LD_LIBRARY_PATH="$path/lib:$LD_LIBRARY_PATH"
    export PATH="$path/bin:$PATH"
    export GZ_CONFIG_PATH="$path/share/gz:$GZ_CONFIG_PATH"
  done
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$p/lib:$p/opt/gz_sim_vendor/lib/gz-sim-8/plugins:$GZ_SIM_SYSTEM_PLUGIN_PATH"
  export GZ_SIM_RESOURCE_PATH="$p/share:$p/opt/gz_sim_vendor/share/gz/gz-sim8:$GZ_SIM_RESOURCE_PATH"
  export GZ_SIM_PHYSICS_ENGINE_PATH="$p/opt/gz_physics_vendor/lib/gz-physics-7/engine-plugins"
  export GZ_RENDERING_PLUGIN_PATH="$p/opt/gz_rendering_vendor/lib/gz-rendering-8/engine-plugins"
  export GZ_GUI_PLUGIN_PATH="$p/opt/gz_gui_vendor/lib/gz-gui-8/plugins"
  export GZ_SIM_GUI_PLUGIN_PATH="$p/opt/gz_sim_vendor/lib/gz-sim-8/plugins/gui"
  export GZ_GUI_PLUGIN_PATH="$GZ_GUI_PLUGIN_PATH:$GZ_SIM_GUI_PLUGIN_PATH"
  export LD_LIBRARY_PATH="$p/opt/gz_ogre_next_vendor/lib/OGRE-Next:$LD_LIBRARY_PATH"
  export GZ_RENDERING_RESOURCE_PATH="$p/opt/gz_rendering_vendor/share/gz/gz-rendering8"
  export SDF_PATH="$p/opt/sdformat_vendor/share/sdformat14/1.10"
fi
export GZ_PARTITION="tire_cell_${USER}"
if [[ -f "$CELL_ROOT/install/local_setup.bash" ]]; then source "$CELL_ROOT/install/local_setup.bash"; fi
export ROS_DOMAIN_ID="${TIRE_DOMAIN:-53}"
