# 灵巧手模块：运动学模型（URDF 生成的数据表 + 正运动学）与五指动捕重映射。
add_library(wbc_hand STATIC
  hand_model.cpp
  hand_retarget.cpp)
target_link_libraries(wbc_hand PUBLIC wbc_options wbc_thirdparty wbc_common)
