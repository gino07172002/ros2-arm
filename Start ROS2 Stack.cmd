@echo off
setlocal
echo ============================================================================
echo  Axiom Arm Cell - WSL2 ROS 2 Humble (MoveIt 2 + ros2_control + Bridge:9100)
echo ============================================================================
echo  Starting WSL2 Ubuntu + MoveIt 2 + ros2_control (first launch ~20-40s)...
echo  Wait until you see: "MoveIt 2 /move_action ready; published workcell PlanningScene"
echo  Tip: Pass use_rviz:=true to compare RViz2 side-by-side with Axiom HMI.
echo.
cd /d "%~dp0ros2_ws"
wsl -e bash -c "bash ./start_arm_cell.sh %*"
pause
