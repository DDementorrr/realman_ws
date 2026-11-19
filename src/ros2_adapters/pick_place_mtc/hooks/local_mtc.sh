# The optional unpacked Humble MTC prefix has no top-level setup script.
# Discover it relative to the installed package, including shared_plugins and
# merged installs; never bake the build machine's home directory into exports.
_pick_place_mtc_root="${COLCON_CURRENT_PREFIX:-${AMENT_CURRENT_PREFIX:-}}"
_pick_place_mtc_depth=0
while [ "$_pick_place_mtc_depth" -lt 5 ]; do
  _pick_place_mtc_prefix="$_pick_place_mtc_root/.third_party/mtc/debroot/opt/ros/humble"
  if [ -d "$_pick_place_mtc_prefix/share/moveit_task_constructor_msgs" ]; then
    case ":${AMENT_PREFIX_PATH:-}:" in
      *":$_pick_place_mtc_prefix:"*) ;;
      *) export AMENT_PREFIX_PATH="$_pick_place_mtc_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}" ;;
    esac
    case ":${LD_LIBRARY_PATH:-}:" in
      *":$_pick_place_mtc_prefix/lib:"*) ;;
      *) export LD_LIBRARY_PATH="$_pick_place_mtc_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
    esac
    for _pick_place_mtc_python in local/lib/python3.10/dist-packages lib/python3.10/site-packages; do
      if [ -d "$_pick_place_mtc_prefix/$_pick_place_mtc_python" ]; then
        case ":${PYTHONPATH:-}:" in
          *":$_pick_place_mtc_prefix/$_pick_place_mtc_python:"*) ;;
          *) export PYTHONPATH="$_pick_place_mtc_prefix/$_pick_place_mtc_python${PYTHONPATH:+:$PYTHONPATH}" ;;
        esac
      fi
    done
    break
  fi
  [ "$_pick_place_mtc_root" != / ] || break
  _pick_place_mtc_root="$(dirname "$_pick_place_mtc_root")"
  _pick_place_mtc_depth=$((_pick_place_mtc_depth + 1))
done
unset _pick_place_mtc_root _pick_place_mtc_depth _pick_place_mtc_prefix _pick_place_mtc_python
