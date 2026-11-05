if status is-interactive
    # Commands to run in interactive sessions can go here
end
if type -q bass; and not set -q ROS_VERSION
    if test -f /opt/ros/humble/setup.bash
        bass source /opt/ros/humble/setup.bash
    end
end

 
# thefuck --alias | source
