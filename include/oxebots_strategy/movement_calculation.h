#pragma once

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "oxebots_interfaces/msg/robot_goal.hpp"
#include "oxebots_interfaces/msg/game_data.hpp"
#include "oxebots_interfaces/msg/robot_prediction.hpp"
#include "oxebots_interfaces/msg/robot_cmd.hpp"
#include "oxebots_interfaces/msg/robot_motion_override.hpp"
#include "oxebots_interfaces/msg/robot_motion_status.hpp"
#include "oxebots_interfaces/msg/game_state.hpp"
#include "oxebots_interfaces/msg/role_assignment.hpp"
#include "oxebots_interfaces/msg/ssl_geometry_data.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/float32.hpp"

#include <optional>
#include <vector>
#include <mutex>
#include <cmath>
#include <chrono>

namespace movement {
    struct Coordinate {
        float x = 0.0f;
        float y = 0.0f;
        float orientation = 0.0f;
    };

    inline double calculateDistance(const Coordinate& a, const Coordinate& b) {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2));
    }
}

class PathFollowerNode : public rclcpp::Node {
public:
    PathFollowerNode();

private:
    void game_data_callback(const oxebots_interfaces::msg::GameData::SharedPtr msg);
    void robot_prediction_callback(const oxebots_interfaces::msg::RobotPrediction::SharedPtr msg);
    void goal_callback(const oxebots_interfaces::msg::RobotGoal::SharedPtr msg);
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void override_callback(const oxebots_interfaces::msg::RobotMotionOverride::SharedPtr msg);
    void geometry_callback(const oxebots_interfaces::msg::SSLGeometryData::SharedPtr msg);
    void game_state_callback(const oxebots_interfaces::msg::GameState::SharedPtr msg);
    void role_callback(const oxebots_interfaces::msg::RoleAssignment::SharedPtr msg);
    void motion_limit_callback(const std_msgs::msg::Float32::SharedPtr msg);
    bool isGoalkeeperLocked() const;
    double getEffectiveLinearParam(const char * base_name, const char * gk_name, bool is_gk) const;
    double getEffectiveAngularParam(const char * base_name, const char * gk_name, bool is_gk) const;
    void clampVelocities(const movement::Coordinate& current_pos, float& vx, float& vy);
    void calculate_and_move();

    // SafetyGate (Capítulo 17.5): 4 verificações independentes sobre o comando final
    // Centraliza o envio para /robot_commands garantindo HALT, teto de velocidade, watchdog e limite de chute.
    void applySafetyGate(oxebots_interfaces::msg::RobotCmdData& cmd, uint8_t& active_mode);
    void publishCommand(oxebots_interfaces::msg::RobotCmdData cmd_data, uint8_t active_mode, bool aligned);

    // Único dono de /robot_commands para este robô (ver comentário grande em calculate_and_move()
    // sobre por que AlignToBall/KickBall/Halt pararam de publicar lá diretamente). Estes três
    // métodos tratam os modos que chegam via /robot_motion_override; a lógica de seguir caminho
    // (D*/linha reta + apontar para o gol) permanece inalterada, no corpo de calculate_and_move(),
    // e roda sempre que não há override ativo (modo NONE, incluindo por expiração de TTL).
    void runAlign(const movement::Coordinate& current_pos, uint8_t mode);
    void runKick(const movement::Coordinate& current_pos);
    void publishHalt();
    void publishStatus(uint8_t active_mode, bool aligned);

    rclcpp::Publisher<oxebots_interfaces::msg::RobotCmd>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<oxebots_interfaces::msg::RobotMotionStatus>::SharedPtr status_pub_;
    rclcpp::Subscription<oxebots_interfaces::msg::GameData>::SharedPtr game_data_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RobotPrediction>::SharedPtr robot_prediction_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RobotGoal>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RobotMotionOverride>::SharedPtr override_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::SSLGeometryData>::SharedPtr geometry_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::GameState>::SharedPtr game_state_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RoleAssignment>::SharedPtr role_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr motion_limit_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::mutex data_mutex_;
    std::optional<movement::Coordinate> target_goal_;
    nav_msgs::msg::Path::SharedPtr last_path_;
    std::optional<double> target_w_;
    // Usado pela repulsão de contato (calculate_and_move()): só age na Fase 1 (D*), onde contato
    // com a bola é acidental. Default DSTAR mantém a repulsão habilitada até o primeiro goal.
    uint8_t target_planner_type_ = oxebots_interfaces::msg::RobotGoal::PLANNER_DSTAR;
    // Espelha RobotGoal::disable_arrival_latch do último /robot_goal recebido — ver comentário no
    // .msg.
    bool disable_arrival_latch_ = false;
    float target_max_speed_ = 0.0f;
    float motion_limit_mps_ = 0.0f;
    // Histerese da repulsão de contato: entra a kContactEnterMm, só desarma a kContactExitMm.
    bool contact_repulsion_active_ = false;

    // Estado filtrado vindo do oxebots_prediction (/robot_predicted) + predição de latência
    oxebots_interfaces::msg::RobotPrediction::SharedPtr last_robot_prediction_;
    std::chrono::steady_clock::time_point last_prediction_time_;
    bool has_robot_prediction_ = false;
    double est_vx_mps_ = 0.0;
    double est_vy_mps_ = 0.0;
    // Fallback EMA quando /robot_predicted está indisponível ou use_kalman_filter=false
    bool has_prev_orientation_ = false;
    double prev_orientation_ = 0.0;
    double filtered_omega_ = 0.0;
    std::chrono::steady_clock::time_point prev_control_time_;

    oxebots_interfaces::msg::GameData::SharedPtr last_game_data_;
    oxebots_interfaces::msg::SSLGeometryData::SharedPtr last_geometry_;
    oxebots_interfaces::msg::GameState::SharedPtr last_game_state_;
    std::chrono::steady_clock::time_point last_game_state_time_;
    static constexpr std::chrono::milliseconds kGameStateTimeout{500};
    int robot_id_ = 0;
    int default_goalkeeper_id_ = 0;
    std::optional<uint32_t> active_goalkeeper_id_;
    bool game_data_received_ = false;

    bool is_yellow_team_ = false;
    bool invert_sides_ = false;

    // --- SafetyGate: Watchdog de 500 ms (Capítulo 17.5) ---
    // Se nenhum /robot_goal nem /robot_motion_override for recebido por mais de kWatchdogTimeout,
    // o controlador zera velocidades e chute e informa MODE_HALT no status.
    static constexpr std::chrono::milliseconds kWatchdogTimeout{500};
    std::chrono::steady_clock::time_point last_intent_time_;
    bool has_received_intent_ = false;
    // Se verdadeiro, uma rota recebida em /robot_<id>/path também renova o watchdog. Só deve ser
    // ligado quando a rota vem de um gerador externo (trajectory_benchmark): o D* republica a
    // rota em timer mesmo com a árvore travada, o que anularia o watchdog.
    bool path_renews_watchdog_ = false;

    // --- Estado do canal de override (Align/Kick/Halt) ---
    // Se nenhum override for recebido por kOverrideTtl, o modo efetivo cai para NONE sozinho:
    // cobre o caso de um leaf (ex: Halt) que simplesmente para de ser ticado pelo BT sem nenhum
    // callback de "estou saindo" para avisar o controlador.
    static constexpr std::chrono::milliseconds kOverrideTtl{200};
    oxebots_interfaces::msg::RobotMotionOverride::SharedPtr last_override_msg_;
    std::chrono::steady_clock::time_point last_override_time_;

    // Estado da máquina de chute, portado de KickBallNode: pré-avança por kick_advance_delay_ms
    // (sem acionar o kicker, para vencer a inércia e garantir contato com a bola), depois dispara
    // por kick_fire_window_ms e aplica kKickCooldown antes de aceitar outro pedido.
    // O cooldown persiste entre ativações, já que só importa para o PRÓXIMO pedido de chute.
    enum class KickPhase { IDLE, ADVANCING, FIRING };
    static constexpr int kDefaultKickAdvanceDelayMs = 120;
    static constexpr int kDefaultKickMinContactMs = 35;
    static constexpr double kDefaultKickContactDistMm = 99.0;
    static constexpr int kDefaultKickFireWindowMs = 180;
    static constexpr std::chrono::milliseconds kKickCooldown{600};
    KickPhase kick_phase_ = KickPhase::IDLE;
    std::chrono::steady_clock::time_point kick_start_time_;
    std::chrono::steady_clock::time_point kick_cooldown_until_;
    uint32_t kick_fire_count_ = 0;
};
