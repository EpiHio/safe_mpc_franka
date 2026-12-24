cmake_minimum_required(VERSION 3.8)
project(safe_mpc_franka)

find_package(ament_cmake REQUIRED)

foreach(node right_arm_state_reader right_arm_mpc_dry_run right_arm_mpc_replay)
  install(PROGRAMS scripts/${node}.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME ${node})
endforeach()

install(FILES scripts/mobile_pouring_mpc.py scripts/right_arm_state_reader.py
  DESTINATION lib/${PROJECT_NAME})

foreach(node arm_ctrl_realworld learner_realworld keyboard_feedback return_to_start)
  install(PROGRAMS real_robot/${node}.py
    DESTINATION lib/${PROJECT_NAME}
    RENAME ${node})
endforeach()
install(PROGRAMS real_robot/return_states.py DESTINATION lib/${PROJECT_NAME})
install(FILES real_robot/real_mpc.py DESTINATION lib/${PROJECT_NAME})
install(FILES real_robot/real_robot.yaml DESTINATION share/${PROJECT_NAME}/real_robot)

install(FILES pose/start_pose.yaml pose/right_start.yaml DESTINATION share/${PROJECT_NAME}/pose)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
