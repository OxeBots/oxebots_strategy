#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "oxebots_interfaces/msg/game_data.hpp"
#include "oxebots_interfaces/msg/robot_goal.hpp"
#include "oxebots_interfaces/msg/robot_motion_override.hpp"
#include "oxebots_strategy/ball_held_timer_condition.hpp"
#include "oxebots_strategy/go_to_point_node.h"
#include "oxebots_strategy/goal_line_defend_node.h"
#include "oxebots_strategy/goalkeeper_node.h"
#include "oxebots_strategy/lateral_clear_node.h"
#include "oxebots_strategy/penalty_keeper_line_node.hpp"
#include "rclcpp/rclcpp.hpp"

namespace oxebots_strategy
{

class GoalkeeperK01K02Test : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_goalkeeper_k01_k02_node");

    auto goal_qos = rclcpp::QoS(rclcpp::KeepLast(10)).transient_local().reliable();
    goal_sub_ = node_->create_subscription<oxebots_interfaces::msg::RobotGoal>(
      "/robot_goal", goal_qos,
      [this](const oxebots_interfaces::msg::RobotGoal::SharedPtr msg) {
        last_goal_ = *msg;
      });

    override_sub_ = node_->create_subscription<oxebots_interfaces::msg::RobotMotionOverride>(
      "/robot_motion_override", 10,
      [this](const oxebots_interfaces::msg::RobotMotionOverride::SharedPtr msg) {
        last_override_ = *msg;
      });

    factory_.registerNodeType<GoalkeeperNode>("Goalkeeper", node_);
    factory_.registerNodeType<PenaltyKeeperLineNode>("PenaltyKeeperLine", node_);
    factory_.registerNodeType<BallHeldTimerCondition>("BallHeldTimer");
    factory_.registerNodeType<GoalLineDefendNode>("GoalLineDefend", node_);
    factory_.registerNodeType<LateralClearNode>("LateralClear", node_);
    factory_.registerNodeType<GoToPointNode>("GoToPoint", node_);

    bb_ = BT::Blackboard::create();
  }

  void populateStandardGeometry(double my_goal_x = -4500.0)
  {
    bb_->set("my_goal_x", my_goal_x);
    bb_->set("own_goal_x", my_goal_x);
    bb_->set("field_width", 6000.0);
    bb_->set("penalty_area_depth", 1000.0);
    bb_->set("penalty_area_width", 2000.0);
    bb_->set("goal_width", 1000.0);
  }

  void populatePoseAndBall(
    uint32_t robot_id, double rx, double ry, double ryaw,
    double bx, double by)
  {
    bb_->set("robot_id", robot_id);
    bb_->set("goalkeeper_id", robot_id);
    bb_->set("is_goalkeeper", true);
    bb_->set("robot_x", rx);
    bb_->set("robot_y", ry);
    bb_->set("robot_yaw", ryaw);
    bb_->set("ball_x", bx);
    bb_->set("ball_y", by);
    bb_->set("ball_vx", 0.0);
    bb_->set("ball_vy", 0.0);
    bb_->set("pose_age_ms", 10.0);
    bb_->set("ball_age_ms", 10.0);
  }

  void spinBriefly()
  {
    rclcpp::spin_some(node_);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<oxebots_interfaces::msg::RobotGoal>::SharedPtr goal_sub_;
  rclcpp::Subscription<oxebots_interfaces::msg::RobotMotionOverride>::SharedPtr override_sub_;
  std::optional<oxebots_interfaces::msg::RobotGoal> last_goal_;
  std::optional<oxebots_interfaces::msg::RobotMotionOverride> last_override_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr bb_;
};

// K01 / SC-17: Identidade dinâmica do goleiro (sem robot_id == 0 fixo) e falha se não for goleiro
TEST_F(GoalkeeperK01K02Test, K01_DynamicGoalkeeperIdAndRoleEnforcement)
{
  populateStandardGeometry(-4500.0);
  populatePoseAndBall(3u, -4400.0, 0.0, 0.0, 0.0, 200.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <Goalkeeper robot_id="{robot_id}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(last_goal_->robot_id, 3u);
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4380.0, 1.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, 200.0, 1.0);

  // Se a Blackboard estiver inconsistente (is_goalkeeper=true, mas goalkeeper_id != robot_id) -> FAILURE
  bb_->set("is_goalkeeper", true);
  bb_->set("goalkeeper_id", 5u);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);

  // Se o robô perde o papel de goleiro (ex.: GC trocou goleiro para 5 ou goleiro ausente = 999)
  bb_->set("is_goalkeeper", false);
  bb_->set("goalkeeper_id", 999u);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

// K01: Goalkeeper, GoalLineDefend e LateralClear devolvem FAILURE sem dados/geometria ou com dados expirados
TEST_F(GoalkeeperK01K02Test, K01_FailureWhenMissingGeometryOrDataOrStale)
{
  auto gk_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <Goalkeeper robot_id="{robot_id}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  // 1. Sem geometria nem dados -> FAILURE
  bb_->set("robot_id", 1u);
  EXPECT_EQ(gk_tree.tickOnce(), BT::NodeStatus::FAILURE);

  // 2. Com geometria, mas sem pose/bola -> FAILURE
  populateStandardGeometry(-4500.0);
  EXPECT_EQ(gk_tree.tickOnce(), BT::NodeStatus::FAILURE);

  // 3. Com geometria e pose/bola válidas -> RUNNING
  populatePoseAndBall(1u, -4400.0, 0.0, 0.0, 0.0, 0.0);
  EXPECT_EQ(gk_tree.tickOnce(), BT::NodeStatus::RUNNING);

  // 4. Com pose_age_ms > 500 ms -> FAILURE
  bb_->set("pose_age_ms", 650.0);
  EXPECT_EQ(gk_tree.tickOnce(), BT::NodeStatus::FAILURE);

  // 5. GoalLineDefend e LateralClear sem geometria -> FAILURE
  auto empty_bb = BT::Blackboard::create();
  empty_bb->set("robot_id", 0u);
  empty_bb->set("ball_x", 0.0);
  empty_bb->set("ball_y", 0.0);

  auto gld_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoalLineDefend robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}"/>
      </BehaviorTree>
    </root>
    )",
    empty_bb);
  EXPECT_EQ(gld_tree.tickOnce(), BT::NodeStatus::FAILURE);

  auto lc_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <LateralClear robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}" kick_speed="{ks}"/>
      </BehaviorTree>
    </root>
    )",
    empty_bb);
  EXPECT_EQ(lc_tree.tickOnce(), BT::NodeStatus::FAILURE);
}

// K01 / SC-25: Limite de posse na área (max_hold_s) força afastamento urgente antes dos 10 s
TEST_F(GoalkeeperK01K02Test, K01_HoldLimitForcesUrgentClearanceInArea)
{
  populateStandardGeometry(-4500.0);
  // Goleiro entre o gol (-4500) e a bola (-4000, 100), próximo da bola (~215 mm),
  // porém fora do cone de pré-chute lateral (dot < 0 -> sem urgência vai ao pré-chute em linha reta)
  populatePoseAndBall(2u, -4100.0, 290.0, -1.08, -4000.0, 100.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <Goalkeeper robot_id="{robot_id}" max_hold_s="0.05" kick_speed="2.8"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  // Antes de estourar max_hold_s: já atrás da bola e a menos de 450 mm, vai em linha reta ao ponto
  // de pré-chute, sem chutar
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE);
  EXPECT_FALSE(last_override_.has_value());

  // Após max_hold_s (50 ms): entra em limpeza urgente (linha reta direto na bola + chute)
  std::this_thread::sleep_for(std::chrono::milliseconds(70));
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE);
  ASSERT_TRUE(last_override_.has_value());
  EXPECT_EQ(last_override_->robot_id, 2u);
  EXPECT_EQ(
    last_override_->mode,
    oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK);
  EXPECT_NEAR(last_override_->kick_speed, 2.8, 1e-3);

  // Edge case (Item 7): se o goleiro estiver adiantado (na frente da bola, rx = -3900 > ball_x = -4000),
  // mesmo em urgent_clear ele deve contornar para trás da bola com D* e NÃO avançar de costas
  last_goal_.reset();
  last_override_.reset();
  bb_->set("robot_x", -3900.0);
  bb_->set("robot_y", 100.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_DSTAR);
  EXPECT_LT(last_goal_->pose.pose.position.x * 1000.0, -4000.0);
}

// K01 / SC-25: Condição BallHeldTimer falha após max_s com a bola parada na área própria
TEST_F(GoalkeeperK01K02Test, K01_BallHeldTimerConditionDetectsStagnantBallInArea)
{
  populateStandardGeometry(-4500.0);
  // Bola fora da área (-2000, 0) -> SUCCESS
  populatePoseAndBall(0u, -4400.0, 0.0, 0.0, -2000.0, 0.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <BallHeldTimer max_s="0.05" area="own_defense"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);

  // Bola entra na área de defesa (-4000, 0) e fica parada: início -> SUCCESS
  bb_->set("ball_x", -4000.0);
  bb_->set("ball_y", 0.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);

  // Passados >= 50 ms parada na área -> FAILURE (gatilho de limpeza urgente)
  std::this_thread::sleep_for(std::chrono::milliseconds(70));
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);

  // Se a bola se move significativamente (>= 80 mm) dentro da área, o timer reinicia -> SUCCESS
  bb_->set("ball_x", -3850.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);

  // Se a visão congelar (ball_age_ms > 500 ms), retorna FAILURE imediatamente
  bb_->set("ball_age_ms", 600.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);
}

// K02 / SC-10: PenaltyKeeperLine mantém o goleiro cravado a 90 mm da linha de gol mesmo com bola na área
TEST_F(GoalkeeperK01K02Test, K02_PenaltyKeeperLineStaysOnGoalLineAt90mm)
{
  populateStandardGeometry(-4500.0);
  // Bola dentro da própria área (-3800, 250) durante pênalti adversário
  populatePoseAndBall(4u, -4400.0, 0.0, 0.0, -3800.0, 250.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <PenaltyKeeperLine side="defend"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(last_goal_->robot_id, 4u);
  // -4500 + 90 = -4410 mm (-4.41 m)
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4410.0, 1.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, 250.0, 1.0);
  EXPECT_TRUE(last_goal_->disable_arrival_latch);
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE);

  // Testando no lado positivo (+4500) e com bola além do limite Y da trave (goal_width=1000 -> limit_y = 410)
  populateStandardGeometry(4500.0);
  bb_->set("ball_x", 3800.0);
  bb_->set("ball_y", -900.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  // +4500 - 90 = +4410 mm
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, 4410.0, 1.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, -410.0, 1.0);
}

// K02 / SC-10: Goalkeeper suporta mode="penalty_def" e mode="hold"
TEST_F(GoalkeeperK01K02Test, K02_GoalkeeperModesPenaltyDefAndHold)
{
  populateStandardGeometry(-4500.0);
  // Bola dentro da área bem na frente do goleiro (-3900, 150)
  populatePoseAndBall(1u, -4250.0, -120.0, 0.25, -3900.0, 150.0);

  // 1. mode="penalty_def": vai para a linha de gol (-4410, 150) e NÃO sai na bola
  auto penalty_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <Goalkeeper robot_id="{robot_id}" mode="penalty_def"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(penalty_tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4410.0, 1.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, 150.0, 1.0);
  EXPECT_TRUE(last_goal_->disable_arrival_latch);
  EXPECT_FALSE(last_override_.has_value());

  // 2. mode="hold": mantém a pose atual do goleiro (-4250, -120, yaw=0.25) com disable_arrival_latch
  auto hold_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <Goalkeeper robot_id="{robot_id}" mode="hold"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(hold_tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4250.0, 1.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, -120.0, 1.0);
  EXPECT_TRUE(last_goal_->disable_arrival_latch);
}

// A1 / SC-17 / R-22: GoToPoint não trata robot_id == 0 como goleiro quando is_goalkeeper=false
TEST_F(GoalkeeperK01K02Test, A1_GoToPointClampsRobot0OutsidePenaltyAreaWhenNotGoalkeeper)
{
  populateStandardGeometry(-4500.0);
  bb_->set("opponent_goal_x", 4500.0);
  // Robô 0 é jogador de linha (goleiro é o robô 1 ou está ausente)
  bb_->set("robot_id", 0u);
  bb_->set("goalkeeper_id", 1u);
  bb_->set("is_goalkeeper", false);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoToPoint robot_id="0" x="-4100.0" y="0.0"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  last_goal_.reset();
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(last_goal_->robot_id, 0u);
  // Área própria: my_goal_x = -4500, depth = 1000 -> borda frontal em x = -3500 mm.
  // Como robot_id=0 NÃO é goleiro, o alvo (-4100, 0) deve ser empurrado para fora da área (x >= -3500).
  EXPECT_GE(last_goal_->pose.pose.position.x * 1000.0, -3500.0 - 1.0);

  // Agora robô 1 é o goleiro (is_goalkeeper=true): pode receber alvo dentro da própria área (-4100, 0)
  bb_->set("robot_id", 1u);
  bb_->set("goalkeeper_id", 1u);
  bb_->set("is_goalkeeper", true);

  auto gk_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoToPoint robot_id="1" x="-4100.0" y="0.0"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  last_goal_.reset();
  EXPECT_EQ(gk_tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_EQ(last_goal_->robot_id, 1u);
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4100.0, 1.0);
}

// GoalLineDefend mantém disable_arrival_latch ativo e intercepta chutes usando fallback ball_vx/ball_vy
TEST_F(GoalkeeperK01K02Test, GoalLineDefendDisablesLatchAndInterceptsViaBlackboardFallback)
{
  populateStandardGeometry(-4500.0);
  populatePoseAndBall(0u, -4200.0, 0.0, 0.0, -2000.0, 100.0);
  bb_->set("ball_vx", -2500.0);
  bb_->set("ball_vy", 200.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoalLineDefend robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_TRUE(last_goal_->disable_arrival_latch);
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE);
  // Em interceptação recua para a profundidade máxima (-4500 + 260 = -4240 mm) e antecipa o Y do chute (> 200 mm)
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, -4240.0, 5.0);
  EXPECT_GT(last_goal_->pose.pose.position.y * 1000.0, 200.0);
}

// LateralClear mantém disable_arrival_latch ativo e antecipa bola em movimento
TEST_F(GoalkeeperK01K02Test, LateralClearDisablesLatchAndPredictsMovingBall)
{
  populateStandardGeometry(-4500.0);
  populatePoseAndBall(0u, -4200.0, -100.0, 0.0, -3800.0, 0.0);
  bb_->set("ball_vx", 0.0);
  bb_->set("ball_vy", 1000.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <LateralClear robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}" kick_speed="{ks}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_TRUE(last_goal_->disable_arrival_latch);
  EXPECT_EQ(
    last_goal_->planner_type,
    oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE);
  // Sem predição o alvo ficaria próximo a y=0; com ball_vy=1000 mm/s deve antecipar para y > 100 mm
  EXPECT_GT(last_goal_->pose.pose.position.y * 1000.0, 100.0);
}

// GoalLineDefend intercepta chutes médios (1.2 m/s do meio-campo) e chutes no canto com margem em Y
TEST_F(GoalkeeperK01K02Test, GoalLineDefendInterceptsMediumAndCornerShots)
{
  // Campo 4.5 m (igual ao do log): my_goal_x = +2250, area 505x1350, gol = 1000
  bb_->set("my_goal_x", 2250.0);
  bb_->set("own_goal_x", 2250.0);
  bb_->set("field_width", 3000.0);
  bb_->set("penalty_area_depth", 505.0);
  bb_->set("penalty_area_width", 1350.0);
  bb_->set("goal_width", 1000.0);

  // 1. Chute médio (1.2 m/s) do meio-campo (x=0 -> d=2250 mm): antes falhava por atrito de 800 mm/s^2
  populatePoseAndBall(0u, 1950.0, 0.0, M_PI, 0.0, 100.0);
  bb_->set("ball_vx", 1200.0);
  bb_->set("ball_vy", 150.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoalLineDefend robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  // x = 2250 - 260 = 1990 mm (profundidade máxima); y = 100 + 150 * (1990 / 1200) = 348.75 mm
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, 1990.0, 5.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, 348.75, 10.0);

  // 2. Chute no canto com ruído (y_goal = 580 mm > half=500 mm, dentro da margem inicial de 150 mm):
  // usa árvore nova (intercepting_=false) para validar a margem de entrada e o clamp na trave (500 mm)
  last_goal_.reset();
  bb_->set("ball_x", 250.0);
  bb_->set("ball_y", 280.0);
  bb_->set("ball_vx", 2000.0);
  bb_->set("ball_vy", 300.0);  // y_goal = 280 + 300 * (2000/2000) = 580 mm; y_line = 541 -> clamp 500
  auto corner_tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoalLineDefend robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);
  EXPECT_EQ(corner_tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_NEAR(last_goal_->pose.pose.position.x * 1000.0, 1990.0, 5.0);
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, 500.0, 5.0);
}

// GoalLineDefend antecipa passes laterais em triangulação usando a velocidade da bola
TEST_F(GoalkeeperK01K02Test, GoalLineDefendTriangulationLeadsLateralBallMotion)
{
  populateStandardGeometry(-4500.0);
  populatePoseAndBall(0u, -4200.0, 0.0, 0.0, -1500.0, 0.0);

  auto tree = factory_.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <GoalLineDefend robot_id="{robot_id}" ball_x="{ball_x}" ball_y="{ball_y}"/>
      </BehaviorTree>
    </root>
    )",
    bb_);

  // Bola parada em (-1500, 0): triangulação centrada em y=0
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  const double static_y_mm = last_goal_->pose.pose.position.y * 1000.0;
  EXPECT_NEAR(static_y_mm, 0.0, 5.0);

  // Passe lateral rápido (+1200 mm/s em Y): antecipa a bola em 300 mm (0,25 s), que projetados na
  // linha de defesa (200 mm de profundidade, bola a 3000 mm do gol) dão 300 * 200 / 3000 = 20 mm
  last_goal_.reset();
  bb_->set("ball_vx", 0.0);
  bb_->set("ball_vy", 1200.0);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  spinBriefly();
  ASSERT_TRUE(last_goal_.has_value());
  EXPECT_NEAR(last_goal_->pose.pose.position.y * 1000.0, static_y_mm + 20.0, 5.0);
}

}  // namespace oxebots_strategy
