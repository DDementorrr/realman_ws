#!/bin/bash
# 2026-11-13 现场实机连接验证
# 检查：ROS域、相机、机械臂反馈、MoveIt链路

set -e

echo "=== 现场实机连接验证 ==="
echo "日期: $(date '+%Y-%m-%d %H:%M:%S')"
echo ""

# 1. 检查ROS域
echo "1. 检查ROS环境"
echo "   ROS_DOMAIN_ID: ${ROS_DOMAIN_ID:-未设置}"
echo "   ROS_LOCALHOST_ONLY: ${ROS_LOCALHOST_ONLY:-未设置}"

if [[ -z "$ROS_DOMAIN_ID" ]]; then
    echo "   ⚠️  警告：ROS_DOMAIN_ID未设置"
fi

# 2. 检查节点
echo ""
echo "2. 检查活动节点"
NODES=$(ros2 node list 2>/dev/null | wc -l)
echo "   发现节点数: $NODES"
if [[ $NODES -eq 0 ]]; then
    echo "   ❌ 无活动节点"
    exit 1
fi
ros2 node list | head -10

# 3. 检查相机话题
echo ""
echo "3. 检查相机话题"
for topic in /camera/color/image_raw /camera/depth/image_rect_raw /camera/color/camera_info; do
    if ros2 topic list | grep -q "^${topic}$"; then
        HZ=$(timeout 3 ros2 topic hz $topic 2>&1 | grep "average rate" | awk '{print $3}')
        echo "   ✓ $topic: ${HZ:-检测中} Hz"
    else
        echo "   ❌ $topic: 不存在"
    fi
done

# 4. 检查机械臂反馈
echo ""
echo "4. 检查机械臂反馈"
if ros2 topic list | grep -q "^/joint_states$"; then
    echo "   ✓ /joint_states 存在"
    timeout 2 ros2 topic echo /joint_states --once > /tmp/js_check.txt 2>&1 || true
    if grep -q "position:" /tmp/js_check.txt; then
        echo "   ✓ 关节位置有数据"
        JOINTS=$(grep -A1 "name:" /tmp/js_check.txt | tail -1 | grep -o "joint[0-9]" | wc -l)
        echo "   关节数: $JOINTS"
    else
        echo "   ❌ 无关节位置数据"
    fi
else
    echo "   ❌ /joint_states 不存在"
fi

# 5. 检查TF
echo ""
echo "5. 检查TF链"
if ros2 topic list | grep -q "^/tf$"; then
    echo "   ✓ /tf 存在"
    # 检查关键frame
    timeout 3 ros2 run tf2_ros tf2_echo base_link Link6 2>/dev/null | head -5 || echo "   ⚠️  base_link→Link6 TF查询超时"
else
    echo "   ❌ /tf 不存在"
fi

# 6. 检查MoveIt
echo ""
echo "6. 检查MoveIt服务"
for srv in /compute_ik /get_planning_scene /plan_kinematic_path; do
    if ros2 service list | grep -q "^${srv}$"; then
        echo "   ✓ $srv"
    else
        echo "   ❌ $srv: 不存在"
    fi
done

# 7. 检查控制器action
echo ""
echo "7. 检查控制器action"
if ros2 action list | grep -q "/rm_group_controller/follow_joint_trajectory"; then
    echo "   ✓ /rm_group_controller/follow_joint_trajectory"
else
    echo "   ❌ FollowJointTrajectory action不存在"
fi

# 8. 检查ArUco节点
echo ""
echo "8. 检查ArUco检测"
if ros2 topic list | grep -q "/commissioning/aruco/observations"; then
    echo "   ✓ ArUco观测话题存在"
    timeout 2 ros2 topic echo /commissioning/aruco/observations --once > /tmp/aruco_check.txt 2>&1 || true
    if grep -q "markers" /tmp/aruco_check.txt; then
        echo "   ✓ ArUco数据有效"
    else
        echo "   ⚠️  ArUco当前无检测"
    fi
else
    echo "   ❌ ArUco话题不存在"
fi

echo ""
echo "=== 验证完成 ==="
