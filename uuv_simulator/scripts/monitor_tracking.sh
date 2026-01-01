#!/bin/bash
# 监控轨迹跟踪效果

echo "=== 轨迹跟踪监控 ==="
echo ""
echo "参考状态:"
rostopic echo /reference_state -n 1
echo ""
echo "当前状态:"
rostopic echo /state -n 1 | grep -E "(x|y|z|psi|u):"
echo ""
echo "控制指令:"
rostopic echo /cmd -n 1
