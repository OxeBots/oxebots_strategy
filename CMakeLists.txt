cmake_minimum_required(VERSION 3.8)
project(oxebots_strategy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(oxebots_interfaces REQUIRED)
find_package(ssl_league_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

set(BT_LEAF_SOURCES
  src/node_registry.cpp
  src/game_conditions.cpp
  src/go_to_point_node.cpp
  src/kick_ball_node.cpp
  src/align_to_ball_node.cpp
  src/update_ball_position_node.cpp
  src/calculate_interception_node.cpp
  src/is_ball_close_condition.cpp
  src/goalkeeper_node.cpp
  src/precision_kick_node.cpp
  src/defender_nodes.cpp
  src/goal_line_defend_node.cpp
  src/is_ball_in_area_condition.cpp
  src/is_ball_closest_condition.cpp
  src/is_ball_in_our_half_condition.cpp
  src/lateral_clear_node.cpp
  src/position_bisector_node.cpp
  src/smother_save_node.cpp
  src/calculate_kickoff_pose.cpp
  src/aim_at.cpp
  src/has_line_of_sight.cpp
  src/keep_distance.cpp
  src/hold_position_node.cpp
  src/avoid_placement_corridor_node.cpp
  src/set_motion_limit_node.cpp
  src/compute_legal_slot_node.cpp
  src/kick_once_node.cpp
  src/wait_ball_in_play_condition.cpp
  src/ball_held_timer_condition.cpp
  src/penalty_keeper_line_node.cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_strategy
    test/test_strategy.cpp
    src/is_ball_in_our_half_condition.cpp
    src/is_ball_in_area_condition.cpp
    src/d_star_planner.cpp
    src/movement_calculation.cpp
    src/go_to_point_node.cpp
  )
  target_compile_definitions(test_strategy PRIVATE
    D_STAR_PLANNER_NO_MAIN
    MOVEMENT_CALCULATION_NO_MAIN
  )
  ament_target_dependencies(test_strategy
    rclcpp
    oxebots_interfaces
    behaviortree_cpp
    geometry_msgs
    nav_msgs
    std_msgs
    visualization_msgs
  )
  target_include_directories(test_strategy PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_add_gtest(test_referee_state_node
    test/test_referee_state_node.cpp
  )
  ament_target_dependencies(test_referee_state_node
    rclcpp
    oxebots_interfaces
    ssl_league_msgs
    geometry_msgs
  )
  target_include_directories(test_referee_state_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_add_gtest(test_role_assigner_node
    test/test_role_assigner_node.cpp
  )
  ament_target_dependencies(test_role_assigner_node
    rclcpp
    oxebots_interfaces
  )
  target_include_directories(test_role_assigner_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_add_gtest(test_strategy_node
    test/test_strategy_node.cpp
    ${BT_LEAF_SOURCES}
  )
  ament_target_dependencies(test_strategy_node
    rclcpp
    oxebots_interfaces
    ssl_league_msgs
    behaviortree_cpp
    ament_index_cpp
    geometry_msgs
    nav_msgs
    std_msgs
    visualization_msgs
  )
  target_include_directories(test_strategy_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  # T05: Master Tree (MainTreeEL) REAL com folhas falsas e blackboard mock (sem ROS ativo). Os XML são
  # lidos direto de behavior_trees/ do código-fonte (MASTER_TREES_DIR), sem depender do install.
  ament_add_gtest(test_master_tree
    test/test_master_tree.cpp
    ${BT_LEAF_SOURCES}
  )
  ament_target_dependencies(test_master_tree
    rclcpp
    oxebots_interfaces
    ssl_league_msgs
    behaviortree_cpp
    ament_index_cpp
    geometry_msgs
    nav_msgs
    std_msgs
    visualization_msgs
  )
  target_include_directories(test_master_tree PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_compile_definitions(test_master_tree PRIVATE
    MASTER_TREES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees"
  )

  ament_add_gtest(test_game_conditions
    test/test_game_conditions.cpp
    src/game_conditions.cpp
  )
  ament_target_dependencies(test_game_conditions
    rclcpp
    behaviortree_cpp
  )
  target_include_directories(test_game_conditions PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  ament_add_gtest(test_compute_legal_slot
    test/test_compute_legal_slot.cpp
    src/compute_legal_slot_node.cpp
  )
  ament_target_dependencies(test_compute_legal_slot
    rclcpp
    behaviortree_cpp
    oxebots_interfaces
  )
  target_include_directories(test_compute_legal_slot PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_executable(
  strategy_node
  src/strategy_node.cpp
  ${BT_LEAF_SOURCES}
)

ament_target_dependencies(
  strategy_node
  rclcpp
  oxebots_interfaces
  ssl_league_msgs
  behaviortree_cpp
  ament_index_cpp
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
)

target_include_directories(strategy_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)


add_executable(
  movement_calculation_node
  src/movement_calculation.cpp
)

ament_target_dependencies(
  movement_calculation_node
  rclcpp
  oxebots_interfaces
  geometry_msgs
  nav_msgs
  visualization_msgs
  sensor_msgs
  std_msgs
  tf2_ros
)

target_include_directories(movement_calculation_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  trajectory_setpoint_node
  src/trajectory_setpoint_node.cpp
)

ament_target_dependencies(
  trajectory_setpoint_node
  rclcpp
  oxebots_interfaces
)

target_include_directories(trajectory_setpoint_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  d_star_planner_node
  src/d_star_planner.cpp
)

ament_target_dependencies(
  d_star_planner_node
  rclcpp
  oxebots_interfaces
  nav_msgs
  geometry_msgs
)

target_include_directories(d_star_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(
  role_assigner_node
  src/role_assigner_node.cpp
)

ament_target_dependencies(
  role_assigner_node
  rclcpp
  oxebots_interfaces
)

add_executable(
  referee_state_node
  src/referee_state_node.cpp
)

ament_target_dependencies(
  referee_state_node
  rclcpp
  oxebots_interfaces
  ssl_league_msgs
  geometry_msgs
)

install(TARGETS
  strategy_node
  movement_calculation_node
  trajectory_setpoint_node
  d_star_planner_node
  role_assigner_node
  referee_state_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY behavior_trees
  DESTINATION share/${PROJECT_NAME}
  PATTERN "legacy" EXCLUDE
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

# --- Ferramentas e testes das Behavior Trees (backlog T01, T02 e A05) ----------------------------
# dump_bt_model: despeja as portas de todas as folhas (usando BT_LEAF_SOURCES + node_registry.cpp)
# para o scripts/validate_bt.py e para o Groot2 (--groot).
add_executable(dump_bt_model src/tools/dump_bt_model.cpp ${BT_LEAF_SOURCES})

ament_target_dependencies(
  dump_bt_model
  rclcpp
  oxebots_interfaces
  ssl_league_msgs
  behaviortree_cpp
  ament_index_cpp
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
)

target_include_directories(dump_bt_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS dump_bt_model DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Harness de semântica da BehaviorTree.CPP (só behaviortree_cpp + gtest, sem ROS).
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bt_semantics test/test_bt_semantics.cpp)
  ament_target_dependencies(test_bt_semantics behaviortree_cpp)

  # Geometria pura do goleiro (passe com corredor/cone e leque de afastar), só biblioteca padrão e gtest.
  ament_add_gtest(test_goalkeeper_geometry test/test_goalkeeper_geometry.cpp)
  target_include_directories(test_goalkeeper_geometry PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # Limites mínimo/máximo de velocidade (linear/angular) e modelo cinemático, só biblioteca padrão e gtest.
  ament_add_gtest(test_velocity_limits test/test_velocity_limits.cpp)
  target_include_directories(test_velocity_limits PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # T02: validador estático das BTs (scripts/validate_bt.py). Roda o dump_bt_model compilado e só
  # achados novos (fora de scripts/validate_bt_baseline.txt) reprovam.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_validate_bt test/test_validate_bt.py
    ENV DUMP_BT_MODEL=${CMAKE_CURRENT_BINARY_DIR}/dump_bt_model
    TIMEOUT 240
  )

  # E08: WaitBallInPlay (regra de bola em jogo; rclcpp só para o log).
  ament_add_gtest(test_wait_ball_in_play
    test/test_wait_ball_in_play.cpp
    src/wait_ball_in_play_condition.cpp
  )
  ament_target_dependencies(test_wait_ball_in_play rclcpp behaviortree_cpp)
  target_include_directories(test_wait_ball_in_play PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # E08: KickOnce (publica/libera o override e confirma pelo deslocamento da bola).
  ament_add_gtest(test_kick_once
    test/test_kick_once.cpp
    src/kick_once_node.cpp
  )
  ament_target_dependencies(test_kick_once rclcpp behaviortree_cpp oxebots_interfaces)
  target_include_directories(test_kick_once PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # E03: geometria do corredor de ball placement e cenário SC-11.
  ament_add_gtest(test_avoid_placement_corridor
    test/test_avoid_placement_corridor.cpp
    src/avoid_placement_corridor_node.cpp
    src/hold_position_node.cpp
    src/set_motion_limit_node.cpp
  )
  ament_target_dependencies(
    test_avoid_placement_corridor
    rclcpp
    oxebots_interfaces
    behaviortree_cpp
    std_msgs
  )
  target_include_directories(test_avoid_placement_corridor PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # E10: defensor agnóstico de lado (IsBallInOpponentField, clamp da área, troca de papel).
  ament_add_gtest(test_defender_nodes
    test/test_defender_nodes.cpp
    src/defender_nodes.cpp
    src/game_conditions.cpp
  )
  ament_target_dependencies(test_defender_nodes rclcpp behaviortree_cpp oxebots_interfaces)
  target_include_directories(test_defender_nodes PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # K01/K02: Goleiro (identidade dinâmica via HasRole, FAILURE sem dados, limite de posse 10 s, PenaltyKeeperLine e modos penalty_def/hold).
  ament_add_gtest(test_goalkeeper_k01_k02
    test/test_goalkeeper_k01_k02.cpp
    src/goalkeeper_node.cpp
    src/penalty_keeper_line_node.cpp
    src/ball_held_timer_condition.cpp
    src/goal_line_defend_node.cpp
    src/lateral_clear_node.cpp
    src/go_to_point_node.cpp
  )
  ament_target_dependencies(test_goalkeeper_k01_k02 rclcpp behaviortree_cpp oxebots_interfaces visualization_msgs)
  target_include_directories(test_goalkeeper_k01_k02 PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # E09/E10/K01: política estática das árvores de produção (sem PrecisionKick, chute <= 3 m/s, guardas
  # reativas, papel por HasRole). Só Python, sem compilar nada.
  ament_add_pytest_test(test_trees_policy test/test_trees_policy.py TIMEOUT 60)

  # T06: launch_testing com processos reais (referee_state_node, movement_calculation_node e
  # strategy_node). Mede o HALT em /robot_commands com o robô a ~1 m/s (SC-02, limite 300 ms; mude por
  # OXEBOTS_HALT_BUDGET_MS). O ROS_DOMAIN_ID é definido dentro do próprio arquivo (isolado do grSim).
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_halt_preempt.launch.py
    TARGET test_halt_preempt
    TIMEOUT 240
  )
  # Mede tempo em processos reais: roda sozinho no ctest (sem os linters e os outros testes do
  # pacote competindo por CPU, o que travava o processo Python do teste e inflava a medida).
  set_tests_properties(test_halt_preempt PROPERTIES RUN_SERIAL TRUE)
endif()

ament_package()