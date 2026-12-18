#include "oxebots_strategy/movement_calculation.h"
#include "oxebots_strategy/velocity_limits.hpp"
#include <algorithm>
#include <cmath>

namespace {
double normalizeAngle(double angle) {
    if (!std::isfinite(angle)) return 0.0;
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}
double normalizeAngleDeg(double angle) {
    if (!std::isfinite(angle)) return 0.0;
    while (angle > 180.0) angle -= 360.0;
    while (angle < -180.0) angle += 360.0;
    return angle;
}
bool sanitizeCmd(oxebots_interfaces::msg::RobotCmdData& cmd) {
    bool had_non_finite = false;
    auto fix = [&had_non_finite](float& v) {
        if (!std::isfinite(v)) {
            v = 0.0f;
            had_non_finite = true;
        }
    };
    fix(cmd.x_velocity);
    fix(cmd.y_velocity);
    fix(cmd.angular_velocity);
    fix(cmd.kick_speed);
    return had_non_finite;
}
}

PathFollowerNode::PathFollowerNode() : Node("path_follower_node") {
    this->declare_parameter("robot_id", 0);
    this->get_parameter("robot_id", robot_id_);
    this->declare_parameter("goalkeeper_id", 0);
    default_goalkeeper_id_ = this->get_parameter("goalkeeper_id").as_int();
    this->declare_parameter("is_yellow_team", false);
    this->declare_parameter("invert_sides", false);
    is_yellow_team_ = this->get_parameter("is_yellow_team").as_bool();
    invert_sides_ = this->get_parameter("invert_sides").as_bool();
    this->declare_parameter("path_renews_watchdog", false);
    path_renews_watchdog_ = this->get_parameter("path_renews_watchdog").as_bool();

    this->declare_parameter("max_linear_speed", 2.0);
    this->declare_parameter("min_linear_speed", 0.0);
    this->declare_parameter("p_gain_linear", 5.0);
    this->declare_parameter("d_gain_linear", 0.0);
    this->declare_parameter("max_linear_accel", 0.0);
    this->declare_parameter("max_angular_speed", 1.0);
    this->declare_parameter("min_angular_speed", 0.0);
    this->declare_parameter("p_gain_angular", 2.2);
    this->declare_parameter("d_gain_angular", 0.25);
    this->declare_parameter("angle_tolerance", 0.04);

    // Ganhos e limites dedicados ao goleiro dinâmico (negativo = usa parâmetro base)
    this->declare_parameter("gk_max_linear_speed", -1.0);
    this->declare_parameter("gk_min_linear_speed", -1.0);
    this->declare_parameter("gk_p_gain_linear", -1.0);
    this->declare_parameter("gk_d_gain_linear", -1.0);
    this->declare_parameter("gk_max_angular_speed", -1.0);
    this->declare_parameter("gk_min_angular_speed", -1.0);
    this->declare_parameter("gk_p_gain_angular", -1.0);
    this->declare_parameter("gk_d_gain_angular", -1.0);
    this->declare_parameter("gk_angle_tolerance", -1.0);
    this->declare_parameter("gk_arrived_deadband_mm", -1.0);

    this->declare_parameter("use_kalman_filter", true);
    this->declare_parameter("latency_comp_s", 0.045);
    this->declare_parameter("kick_advance_delay_ms", kDefaultKickAdvanceDelayMs);
    this->declare_parameter("kick_min_contact_ms", kDefaultKickMinContactMs);
    this->declare_parameter("kick_contact_dist_mm", kDefaultKickContactDistMm);
    this->declare_parameter("kick_fire_window_ms", kDefaultKickFireWindowMs);
    // --- Distância de Lookahead (Pure Pursuit) ---
    // Padrão calibrado: 140.0 mm (~2.8 células do grid do D* de 50 mm).
    // Filtra o efeito escada da grade e evita correções agressivas de rota/zigue-zague sem cortar curvas.
    this->declare_parameter("lookahead_distance", 140.0); // mm

    std::string robot_prefix = "/robot_" + std::to_string(robot_id_);

    cmd_vel_pub_ = this->create_publisher<oxebots_interfaces::msg::RobotCmd>("/robot_commands", rclcpp::SensorDataQoS());
    status_pub_ = this->create_publisher<oxebots_interfaces::msg::RobotMotionStatus>("/robot_motion_status", 10);

    game_data_sub_ = this->create_subscription<oxebots_interfaces::msg::GameData>(
        "/game_data", 10, std::bind(&PathFollowerNode::game_data_callback, this, std::placeholders::_1));

    robot_prediction_sub_ = this->create_subscription<oxebots_interfaces::msg::RobotPrediction>(
        "/robot_predicted", 10,
        std::bind(&PathFollowerNode::robot_prediction_callback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<oxebots_interfaces::msg::RobotGoal>(
        "/robot_goal", rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&PathFollowerNode::goal_callback, this, std::placeholders::_1));

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        robot_prefix + "/path", 10, std::bind(&PathFollowerNode::path_callback, this, std::placeholders::_1));

    override_sub_ = this->create_subscription<oxebots_interfaces::msg::RobotMotionOverride>(
        "/robot_motion_override", 10, std::bind(&PathFollowerNode::override_callback, this, std::placeholders::_1));

    // Assina a geometria oficial do campo para bloquear entrada na área de pênalti dinamicamente
    geometry_sub_ = this->create_subscription<oxebots_interfaces::msg::SSLGeometryData>(
        "/field_geometry", rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&PathFollowerNode::geometry_callback, this, std::placeholders::_1));

    // Assina o estado global de jogo consolidado pelo referee_state_node (SafetyGate)
    game_state_sub_ = this->create_subscription<oxebots_interfaces::msg::GameState>(
        "/game_state", rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&PathFollowerNode::game_state_callback, this, std::placeholders::_1));

    // Assina atribuição dinâmica de papéis para identificar o goleiro sem ID fixo
    role_sub_ = this->create_subscription<oxebots_interfaces::msg::RoleAssignment>(
        "/role_assignment", rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&PathFollowerNode::role_callback, this, std::placeholders::_1));

    // Assina o limite explícito de velocidade publicado pela folha SetMotionLimit (SafetyGate)
    motion_limit_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/robot_motion_limit", rclcpp::QoS(1).transient_local().reliable(),
        std::bind(&PathFollowerNode::motion_limit_callback, this, std::placeholders::_1));

    // Loop de controle a 50 Hz (20ms) em vez de 20 Hz (50ms) para reduzir atraso de malha e overshoot angular
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20), std::bind(&PathFollowerNode::calculate_and_move, this));

    RCLCPP_INFO(this->get_logger(), "Seguidor de Caminho iniciado para o robô %d ouvindo %s/path", robot_id_, robot_prefix.c_str());
}

void PathFollowerNode::geometry_callback(const oxebots_interfaces::msg::SSLGeometryData::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_geometry_ = msg;
}

void PathFollowerNode::game_state_callback(const oxebots_interfaces::msg::GameState::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (last_game_state_ && last_game_state_->phase != msg->phase &&
        msg->phase == oxebots_interfaces::msg::GameState::PHASE_RUN) {
        motion_limit_mps_ = 0.0f; // Restaura teto nominal do jogo ao entrar em PHASE_RUN
    }
    last_game_state_ = msg;
    last_game_state_time_ = std::chrono::steady_clock::now();
}

void PathFollowerNode::role_callback(const oxebots_interfaces::msg::RoleAssignment::SharedPtr msg) {
    if (!msg) return;
    std::lock_guard<std::mutex> lock(data_mutex_);
    active_goalkeeper_id_ = msg->goalkeeper_id;
}

bool PathFollowerNode::isGoalkeeperLocked() const {
    if (active_goalkeeper_id_.has_value()) {
        return static_cast<uint32_t>(robot_id_) == *active_goalkeeper_id_;
    }
    if (last_game_state_ && !last_game_state_->stale) {
        return static_cast<uint32_t>(robot_id_) == last_game_state_->our_goalkeeper_id;
    }
    return robot_id_ == default_goalkeeper_id_;
}

double PathFollowerNode::getEffectiveLinearParam(const char * base_name, const char * gk_name, bool is_gk) const {
    if (is_gk) {
        const double gk_val = this->get_parameter(gk_name).as_double();
        if (std::isfinite(gk_val) && gk_val >= 0.0) {
            return gk_val;
        }
    }
    return this->get_parameter(base_name).as_double();
}

double PathFollowerNode::getEffectiveAngularParam(const char * base_name, const char * gk_name, bool is_gk) const {
    if (is_gk) {
        const double gk_val = this->get_parameter(gk_name).as_double();
        if (std::isfinite(gk_val) && gk_val >= 0.0) {
            return gk_val;
        }
    }
    return this->get_parameter(base_name).as_double();
}

void PathFollowerNode::motion_limit_callback(const std_msgs::msg::Float32::SharedPtr msg) {
    if (!msg || !std::isfinite(msg->data)) return;
    std::lock_guard<std::mutex> lock(data_mutex_);
    // Valores <= 0.0 limpam o override dinâmico, restaurando o teto nominal do GameState/controlador
    motion_limit_mps_ = (msg->data > 0.0f) ? msg->data : 0.0f;
}

void PathFollowerNode::clampVelocities(const movement::Coordinate& current_pos, float& vx, float& vy) {
    if (!last_geometry_) return;

    float field_length = static_cast<float>(last_geometry_->field.field_length);
    float penalty_depth = static_cast<float>(last_geometry_->field.penalty_area_depth);
    float penalty_width = static_cast<float>(last_geometry_->field.penalty_area_width);
    if (field_length <= 0.0f || penalty_depth <= 0.0f || penalty_width <= 0.0f) return;

    // effective_is_yellow == "nosso gol está em x positivo". Com GameState, o lado vem do GC e acompanha a
    // troca de lados do 2o tempo; os parâmetros is_yellow_team/invert_sides só valem sem GameState. Antes
    // eram a única fonte: após a troca o goleiro era barrado na própria área (tratada como inimiga).
    bool effective_is_yellow = invert_sides_ ? !is_yellow_team_ : is_yellow_team_;
    if (last_game_state_) {
        effective_is_yellow = last_game_state_->our_goal_positive_x;
    }

    // Área aliada sem margem extra (0mm); área inimiga com margem de 8cm (80mm), aplicável aos dois lados.
    constexpr float kAllyMarginMm = 0.0f;
    constexpr float kEnemyMarginMm = 80.0f;
    float pos_margin = effective_is_yellow ? kAllyMarginMm : kEnemyMarginMm;
    float neg_margin = effective_is_yellow ? kEnemyMarginMm : kAllyMarginMm;

    float pos_area_x_limit = (field_length / 2.0f) - penalty_depth - pos_margin;
    float pos_area_y_limit = (penalty_width / 2.0f) + pos_margin;
    float neg_area_x_limit = (field_length / 2.0f) - penalty_depth - neg_margin;
    float neg_area_y_limit = (penalty_width / 2.0f) + neg_margin;

    float rx = current_pos.x;
    float ry = current_pos.y;

    bool block_positive = true;
    bool block_negative = true;

    const bool is_gk = isGoalkeeperLocked();
    if (is_gk) {
        // O goleiro pode entrar na própria área, mas não na adversária
        if (effective_is_yellow) {
            block_positive = false;
        } else {
            block_negative = false;
        }
    }

    const double max_lin = getEffectiveLinearParam("max_linear_speed", "gk_max_linear_speed", is_gk);
    const double min_lin = getEffectiveLinearParam("min_linear_speed", "gk_min_linear_speed", is_gk);
    const float area_push_speed = static_cast<float>(
        std::max(0.3, movement::effectiveMinSpeed(min_lin, max_lin)));

    // 1. Bloqueia área positiva (X > pos_area_x_limit, |Y| < pos_area_y_limit)
    // Distingue entre a linha frontal (pen_x <= pen_y) e as linhas laterais (pen_y < pen_x)
    // para que um robô contornando pela lateral da área NUNCA tenha seu vx bloqueado/invertido!
    if (block_positive && rx >= pos_area_x_limit && std::abs(ry) < pos_area_y_limit) {
        float pen_x = rx - pos_area_x_limit;
        float pen_y = pos_area_y_limit - std::abs(ry);
        if (pen_y < pen_x) {
            // Na lateral da área positiva: bloqueia/empurra apenas em Y, deixando vx livre
            if (ry >= 0.0f) {
                if (vy < 0.0f) vy = 0.0f;
                if (pen_y > 25.0f) vy = area_push_speed;
            } else {
                if (vy > 0.0f) vy = 0.0f;
                if (pen_y > 25.0f) vy = -area_push_speed;
            }
        } else {
            // Na frente da área positiva: bloqueia/empurra apenas em X, deixando vy livre
            if (vx > 0.0f) vx = 0.0f;
            if (pen_x > 30.0f) vx = -area_push_speed;
        }
    }

    // 2. Bloqueia área negativa (X < -neg_area_x_limit, |Y| < neg_area_y_limit)
    if (block_negative && rx <= -neg_area_x_limit && std::abs(ry) < neg_area_y_limit) {
        float pen_x = -neg_area_x_limit - rx;
        float pen_y = neg_area_y_limit - std::abs(ry);
        if (pen_y < pen_x) {
            // Na lateral da área negativa: bloqueia/empurra apenas em Y, deixando vx livre
            if (ry >= 0.0f) {
                if (vy < 0.0f) vy = 0.0f;
                if (pen_y > 25.0f) vy = area_push_speed;
            } else {
                if (vy > 0.0f) vy = 0.0f;
                if (pen_y > 25.0f) vy = -area_push_speed;
            }
        } else {
            // Na frente da área negativa: bloqueia/empurra apenas em X, deixando vy livre
            if (vx < 0.0f) vx = 0.0f;
            if (pen_x > 30.0f) vx = area_push_speed;
        }
    }
}

void PathFollowerNode::goal_callback(const oxebots_interfaces::msg::RobotGoal::SharedPtr msg) {
    if (msg->robot_id != robot_id_) return;
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_goal_ = movement::Coordinate{
        (float)(msg->pose.pose.position.x * 1000.0),
        (float)(msg->pose.pose.position.y * 1000.0)
    };
    const auto& q = msg->pose.pose.orientation;
    target_w_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    target_planner_type_ = msg->planner_type;
    disable_arrival_latch_ = msg->disable_arrival_latch;
    target_max_speed_ = msg->max_speed;

    // SafetyGate: renova o watchdog por nova intenção vinda da árvore
    last_intent_time_ = std::chrono::steady_clock::now();
    has_received_intent_ = true;

    // Se havia um MODE_HALT segurado em override, a chegada de um novo goal libera explicitamente o robô
    if (last_override_msg_ && last_override_msg_->mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT) {
        last_override_msg_.reset();
    }
}

void PathFollowerNode::path_callback(const nav_msgs::msg::Path::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_path_ = msg;
    // Só objetivo (/robot_goal) e override vindos da árvore contam como intenção (SC-26). A rota do
    // D* chega em timer mesmo com a árvore travada; só um gerador externo opta por renovar com ela.
    if (path_renews_watchdog_ && msg && !msg->poses.empty()) {
        last_intent_time_ = std::chrono::steady_clock::now();
        has_received_intent_ = true;
    }
}

void PathFollowerNode::override_callback(const oxebots_interfaces::msg::RobotMotionOverride::SharedPtr msg) {
    if (static_cast<int>(msg->robot_id) != robot_id_) return;
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_override_msg_ = msg;
    last_override_time_ = std::chrono::steady_clock::now();

    // SafetyGate: renova o watchdog por nova intenção vinda da árvore
    last_intent_time_ = last_override_time_;
    has_received_intent_ = true;
}

void PathFollowerNode::game_data_callback(const oxebots_interfaces::msg::GameData::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_game_data_ = msg;
    game_data_received_ = true;
}

void PathFollowerNode::robot_prediction_callback(
    const oxebots_interfaces::msg::RobotPrediction::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_robot_prediction_ = msg;
    last_prediction_time_ = std::chrono::steady_clock::now();
    has_robot_prediction_ = (msg != nullptr);
}

void PathFollowerNode::calculate_and_move() {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (!game_data_received_ || !last_game_data_) {
        return;
    }

    movement::Coordinate current_pos;
    bool found_me = false;
    for (const auto& ally : last_game_data_->robots.allies) {
        if (static_cast<int>(ally.id) == robot_id_) {
            current_pos = {ally.x, ally.y, ally.orientation};
            found_me = true;
            break;
        }
    }
    if (!found_me) return;

    auto now_ctrl = std::chrono::steady_clock::now();
    const bool use_kf = this->get_parameter("use_kalman_filter").as_bool();
    const double latency_comp_s = this->get_parameter("latency_comp_s").as_double();

    // Usa o estado filtrado pelo Kalman 6D do oxebots_prediction (/robot_predicted) quando recente,
    // projetando a pose para (agora + latency_comp_s). Se indisponível, cai no fallback via /game_data.
    bool used_prediction = false;
    if (use_kf && has_robot_prediction_ && last_robot_prediction_) {
        const double pred_age_s = std::chrono::duration<double>(now_ctrl - last_prediction_time_).count();
        if (pred_age_s >= 0.0 && pred_age_s < 0.25) {
            for (const auto& ally : last_robot_prediction_->allies) {
                if (static_cast<int>(ally.id) == robot_id_ &&
                    std::isfinite(ally.x) && std::isfinite(ally.y) && std::isfinite(ally.orientation) &&
                    std::isfinite(ally.vx) && std::isfinite(ally.vy) && std::isfinite(ally.vorientation)) {
                    double px_mm = ally.x;
                    double py_mm = ally.y;
                    double pth_rad = ally.orientation;
                    const double vx_mps = ally.vx / 1000.0;
                    const double vy_mps = ally.vy / 1000.0;
                    const double omega = ally.vorientation;
                    movement::projectPredictedPoseMm(
                        px_mm, py_mm, pth_rad, vx_mps, vy_mps, omega, pred_age_s, latency_comp_s);
                    current_pos.x = static_cast<float>(px_mm);
                    current_pos.y = static_cast<float>(py_mm);
                    current_pos.orientation = static_cast<float>(pth_rad);
                    est_vx_mps_ = vx_mps;
                    est_vy_mps_ = vy_mps;
                    filtered_omega_ = omega;
                    used_prediction = true;
                    break;
                }
            }
        }
    }

    if (!used_prediction) {
        // Fallback EMA quando /robot_predicted está indisponível ou use_kalman_filter=false
        est_vx_mps_ = 0.0;
        est_vy_mps_ = 0.0;
        if (has_prev_orientation_) {
            double dt = std::chrono::duration<double>(now_ctrl - prev_control_time_).count();
            if (dt > 1e-3 && dt < 0.5) {
                double raw_omega = normalizeAngle(current_pos.orientation - prev_orientation_) / dt;
                filtered_omega_ = 0.6 * filtered_omega_ + 0.4 * raw_omega;
            }
        } else {
            has_prev_orientation_ = true;
        }
        prev_orientation_ = current_pos.orientation;
        prev_control_time_ = now_ctrl;
    }

    // --- Canal de override (Align/Kick/Halt) ---
    // Único dono de /robot_commands para este robô: AlignToBallNode, KickBallNode e a ação Halt
    // (strategy_node.cpp) não publicam mais lá diretamente, só pedem um modo aqui via
    // /robot_motion_override. Isso elimina a corrida de publishers que causava vários bugs
    // (ver histórico em git log) — três/quatro nós independentes escrevendo no mesmo tópico sem
    // coordenação. O modo cai para NONE (comportamento padrão de seguir caminho, abaixo) tanto
    // quando o leaf libera explicitamente quanto quando um override simplesmente para de chegar
    // por mais que kOverrideTtl (proteção para casos como Halt, que não tem callback de saída).
    uint8_t effective_mode = oxebots_interfaces::msg::RobotMotionOverride::MODE_NONE;
    if (last_override_msg_) {
        if (last_override_msg_->mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT) {
            // MODE_HALT não expira por TTL de 200 ms (elimina a janela de 300 ms descrita no Cap. 17.5)
            effective_mode = oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT;
        } else if ((std::chrono::steady_clock::now() - last_override_time_) < kOverrideTtl) {
            effective_mode = last_override_msg_->mode;
        }
    }

    // Diagnóstico temporário: avisa sempre que o robô encostar (ou quase) na bola FORA do chute
    // intencional (MODE_KICK) — raio do robô (~75mm) + raio da bola (~22mm) ~ 97mm de contato
    // real. Ajuda a identificar em qual fase/estado exatamente a colisão relatada (bola atrás,
    // robô não desvia) está acontecendo, já que não há nenhum outro marcador de contato no log.
    if (effective_mode != oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK) {
        double ball_dist = std::hypot(last_game_data_->ball.x - current_pos.x, last_game_data_->ball.y - current_pos.y);
        if (ball_dist < 100.0) {
            RCLCPP_WARN(this->get_logger(),
                "Robô %d PERTO/ENCOSTANDO na bola fora do chute: dist=%.1fmm modo=%d heading=%.1fdeg "
                "robot(%.1f,%.1f) ball(%.1f,%.1f)",
                robot_id_, ball_dist, effective_mode, current_pos.orientation * 180.0 / M_PI,
                current_pos.x, current_pos.y, last_game_data_->ball.x, last_game_data_->ball.y);
        }
    }

    if (effective_mode != oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK) {
        if (kick_phase_ == KickPhase::FIRING) {
            kick_cooldown_until_ = now_ctrl + kKickCooldown;
        }
        kick_phase_ = KickPhase::IDLE;
    }

    if (effective_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT) {
        publishHalt();
        return;
    }
    if (effective_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK) {
        runKick(current_pos);
        return;
    }
    if (effective_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_ALIGN_TO_BALL ||
        effective_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_ALIGN_TO_ANGLE) {
        runAlign(current_pos, effective_mode);
        return;
    }

    // --- Comportamento padrão: seguir caminho (D*/linha reta) + apontar para o gol ---
    const bool is_gk = isGoalkeeperLocked();
    movement::Coordinate target_pt;
    bool target_found = false;
    bool picked_lookahead_waypoint = false;
    double lookahead_dist = this->get_parameter("lookahead_distance").as_double();

    // Bypass de baixa latência para o goleiro em linha reta: segue diretamente o /robot_goal
    // sem esperar o roundtrip do DStarPlannerNode nem sofrer atraso de lookahead.
    if (is_gk &&
        target_planner_type_ == oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE &&
        target_goal_.has_value()) {
        target_pt = *target_goal_;
        target_found = true;
        picked_lookahead_waypoint = false;
    } else if (last_path_ && !last_path_->poses.empty()) {
            for (const auto& pose_stamped : last_path_->poses) {
                float px = pose_stamped.pose.position.x * 1000.0f;
                float py = pose_stamped.pose.position.y * 1000.0f;
                double d = std::hypot(px - current_pos.x, py - current_pos.y);

                if (d > lookahead_dist) {
                    const auto& q = pose_stamped.pose.orientation;
                    float qw = std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
                    target_pt = {px, py, qw};
                    target_found = true;
                    picked_lookahead_waypoint = true;
                    break;
                }
            }
            if (!target_found) {
                const auto& q = last_path_->poses.back().pose.orientation;
                float qw = std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
                target_pt = {
                    (float)last_path_->poses.back().pose.position.x * 1000.0f,
                    (float)last_path_->poses.back().pose.position.y * 1000.0f,
                    qw
                };
                target_found = true;
            }
        } else if (last_path_ && last_path_->poses.empty()) {
            // Rota vazia recebida: parar o robô via SafetyGate
            oxebots_interfaces::msg::RobotCmdData cmd_data;
            cmd_data.id = robot_id_;
            cmd_data.x_velocity = 0.0f;
            cmd_data.y_velocity = 0.0f;
            cmd_data.angular_velocity = 0.0f;
            publishCommand(cmd_data, oxebots_interfaces::msg::RobotMotionOverride::MODE_NONE, false);
            return;
        }

    if (!target_found) {
        auto now = std::chrono::steady_clock::now();
        bool watchdog_expired = !has_received_intent_ || (now - last_intent_time_) > kWatchdogTimeout;
        bool is_halt = last_game_state_ && (
            last_game_state_->phase == oxebots_interfaces::msg::GameState::PHASE_HALT ||
            last_game_state_->phase == oxebots_interfaces::msg::GameState::PHASE_TIMEOUT);
        if (watchdog_expired || is_halt) {
            publishHalt();
        }
        return;
    }

    oxebots_interfaces::msg::RobotCmdData cmd_data;
    cmd_data.id = robot_id_;

    // --- Controle Linear (distância ao alvo, calculada antes do controle angular) ---
    double dist_to_target = std::hypot(target_pt.x - current_pos.x, target_pt.y - current_pos.y);

    // Se tivermos um alvo final, checamos se chegamos nele
    double check_dist = target_goal_.has_value() ?
        std::hypot(target_goal_->x - current_pos.x, target_goal_->y - current_pos.y) : dist_to_target;

    // Abaixo desta distância o alvo é considerado "alcançado": zera velocidade e libera o
    // controle angular (ver disable_arrival_latch_ abaixo). Precisa ficar abaixo de qualquer
    // tolerância usada nas árvores de comportamento.
    constexpr double kControlDtS = 0.02;
    constexpr double kArrivedDistanceMm = 10.0;
    const double max_lin = getEffectiveLinearParam("max_linear_speed", "gk_max_linear_speed", is_gk);
    const double min_lin = getEffectiveLinearParam("min_linear_speed", "gk_min_linear_speed", is_gk);
    const double eff_min_lin = movement::effectiveMinSpeed(min_lin, max_lin);
    const double arrived_dist_mm = movement::effectiveArrivalDistanceMm(
        kArrivedDistanceMm, min_lin, max_lin, kControlDtS);
    // Alvos publicados com tolerance<=0 (GoToPoint "nunca chega formalmente", ex: pontos de carga
    // deliberadamente além da bola) nunca travam aqui mesmo cruzando os 10mm — ver RobotGoal.msg.
    bool arrived = !disable_arrival_latch_ && (check_dist < arrived_dist_mm || dist_to_target < 0.001);

    // --- Controle Angular (PD com amortecimento derivativo) ---
    // Só solta a autoridade angular em `arrived` quando o alinhamento angular também já convergiu,
    // evitando que o robô pare de girar a <10mm do ponto antes de atingir a orientação do GoToPoint.
    double angle_err = 0.0;
    bool has_target_w = target_w_.has_value();
    double desired_w = 0.0;
    bool should_control_w = false;
    const double max_ang = getEffectiveAngularParam("max_angular_speed", "gk_max_angular_speed", is_gk);
    const double min_ang = getEffectiveAngularParam("min_angular_speed", "gk_min_angular_speed", is_gk);
    const double base_angle_tol = getEffectiveAngularParam("angle_tolerance", "gk_angle_tolerance", is_gk);
    const double angle_tol = movement::effectiveAngleToleranceRad(
        base_angle_tol, min_ang, max_ang, kControlDtS);

    bool angle_arrived = !has_target_w || (std::abs(normalizeAngle(*target_w_ - current_pos.orientation)) < angle_tol);

    if (arrived && angle_arrived) {
        cmd_data.angular_velocity = 0.0;
        target_w_.reset();
        has_target_w = false;
    } else if (has_target_w) {
        desired_w = *target_w_;
        should_control_w = true;
    } else if (target_found) {
        desired_w = target_pt.orientation;
        should_control_w = true;
    }

    if (should_control_w) {
        angle_err = normalizeAngle(desired_w - current_pos.orientation);
        if (std::abs(angle_err) < angle_tol) {
            cmd_data.angular_velocity = 0.0;
        } else {
            double p_ang = getEffectiveAngularParam("p_gain_angular", "gk_p_gain_angular", is_gk);
            double d_ang = getEffectiveAngularParam("d_gain_angular", "gk_d_gain_angular", is_gk);
            cmd_data.angular_velocity = static_cast<float>(
                movement::applyPdAngularSpeedWithFloor(
                    angle_err, filtered_omega_, p_ang, d_ang, min_ang, max_ang));
        }
    }

    // Quando disable_arrival_latch_ está ativo (ex.: HoldPosition, Goalkeeper hold, PenaltyKeeperLine),
    // evita que o piso mínimo ou ruído de visão cause oscilação no lugar.
    const double gk_deadband = this->get_parameter("gk_arrived_deadband_mm").as_double();
    const double deadband_mm = (is_gk && disable_arrival_latch_ && gk_deadband > 0.0)
        ? std::max(arrived_dist_mm, gk_deadband)
        : arrived_dist_mm;
    const bool within_min_speed_deadband =
        disable_arrival_latch_ &&
        ((eff_min_lin > 0.0 && check_dist < deadband_mm) ||
         (is_gk && gk_deadband > 0.0 && check_dist < gk_deadband));

    if (arrived || within_min_speed_deadband) {
        cmd_data.x_velocity = 0.0;
        cmd_data.y_velocity = 0.0;
    } else if (dist_to_target < 1e-3) {
        cmd_data.x_velocity = 0.0;
        cmd_data.y_velocity = 0.0;
    } else {
        double p_lin = getEffectiveLinearParam("p_gain_linear", "gk_p_gain_linear", is_gk);
        double d_lin = std::max(0.0, getEffectiveLinearParam("d_gain_linear", "gk_d_gain_linear", is_gk));
        double max_accel = std::max(0.0, this->get_parameter("max_linear_accel").as_double());

        // Pure Pursuit: direção vem do waypoint de lookahead, mas a magnitude de velocidade usa a
        // distância restante até o objetivo final (ou fim da rota) para não travar em p_lin * lookahead.
        const double final_goal_dist_mm = target_goal_.has_value()
            ? check_dist
            : ((last_path_ && !last_path_->poses.empty())
                ? std::hypot(
                    static_cast<double>(last_path_->poses.back().pose.position.x) * 1000.0 - current_pos.x,
                    static_cast<double>(last_path_->poses.back().pose.position.y) * 1000.0 - current_pos.y)
                : dist_to_target);
        double ex_m = 0.0;
        double ey_m = 0.0;
        const double speed_dist_m = movement::computePurePursuitErrorVectorM(
            current_pos.x, current_pos.y, target_pt.x, target_pt.y,
            final_goal_dist_mm, picked_lookahead_waypoint, ex_m, ey_m);
        const bool damp_along_error =
            !picked_lookahead_waypoint || (target_goal_.has_value() && check_dist <= lookahead_dist);
        double v_cmd_x = 0.0;
        double v_cmd_y = 0.0;
        movement::computePdLinearVectorWithFloor(
            ex_m, ey_m, est_vx_mps_, est_vy_mps_, p_lin, d_lin, min_lin, max_lin,
            damp_along_error, v_cmd_x, v_cmd_y);

        double v_mag = std::hypot(v_cmd_x, v_cmd_y);
        double v_brake_cap = (max_accel > 0.0)
            ? std::min(max_lin, std::sqrt(2.0 * max_accel * speed_dist_m))
            : max_lin;
        if (v_mag > v_brake_cap && v_mag > 1e-9) {
            double scale = v_brake_cap / v_mag;
            v_cmd_x *= scale;
            v_cmd_y *= scale;
        }

        // Prioriza alinhar antes de avançar perto do alvo para robôs de linha; em defesas do goleiro
        // (disable_arrival_latch_ = true), erro angular NUNCA pode frear o deslocamento lateral/interceptação.
        constexpr double kAlignmentPriorityRangeMm = 100.0;
        if (has_target_w && check_dist < kAlignmentPriorityRangeMm && !(is_gk && disable_arrival_latch_)) {
            double alignment_factor = std::max(0.0, std::cos(angle_err));
            v_cmd_x *= alignment_factor;
            v_cmd_y *= alignment_factor;
        }

        float vx_out = static_cast<float>(v_cmd_x);
        float vy_out = static_cast<float>(v_cmd_y);
        movement::applyMinMaxLinearVector(vx_out, vy_out, min_lin, max_lin);

        cmd_data.x_velocity = vx_out;
        cmd_data.y_velocity = vy_out;
    }

    // Repulsão de contato — só na Fase 1 (D*), onde qualquer contato com a bola é acidental (na
    // Fase 2/straight_line, chegar perto é o objetivo). Age no mesmo ciclo de 50ms em que o
    // contato é detectado, sem esperar o roundtrip árvore→D*→path. Histerese (entra a 100mm, só
    // desarma a 130mm) evita flapping na borda; complementa o ball_contact_threshold_mm do
    // GoToPoint, que força um replanejamento completo se o contato persistir.
    if (last_game_data_ && !arrived && target_planner_type_ == oxebots_interfaces::msg::RobotGoal::PLANNER_DSTAR) {
        double bdx = current_pos.x - last_game_data_->ball.x;
        double bdy = current_pos.y - last_game_data_->ball.y;
        double ball_dist = std::hypot(bdx, bdy);
        constexpr double kContactEnterMm = 100.0;
        constexpr double kContactExitMm = 130.0;

        if (contact_repulsion_active_) {
            if (ball_dist > kContactExitMm) contact_repulsion_active_ = false;
        } else if (ball_dist < kContactEnterMm) {
            contact_repulsion_active_ = true;
        }

        if (contact_repulsion_active_ && ball_dist > 1e-3) {
            double repel_speed = max_lin * std::clamp(1.0 - ball_dist / kContactExitMm, 0.0, 1.0);
            repel_speed = movement::applyMinMaxLinearSpeed(repel_speed, min_lin, max_lin);
            cmd_data.x_velocity = static_cast<float>((bdx / ball_dist) * repel_speed);
            cmd_data.y_velocity = static_cast<float>((bdy / ball_dist) * repel_speed);
            cmd_data.angular_velocity = 0.0;
        }
    }

    // Trava de segurança de velocidade para impedir entrada na área de pênalti (baseada em /field_geometry)
    clampVelocities(current_pos, cmd_data.x_velocity, cmd_data.y_velocity);

    if (sanitizeCmd(cmd_data)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Robô %d: comando continha NaN/Inf em calculate_and_move e foi zerado.", robot_id_);
    }

    publishCommand(cmd_data, oxebots_interfaces::msg::RobotMotionOverride::MODE_NONE, false);
}

void PathFollowerNode::publishStatus(uint8_t active_mode, bool aligned) {
    auto msg = std::make_unique<oxebots_interfaces::msg::RobotMotionStatus>();
    msg->robot_id = robot_id_;
    msg->active_mode = active_mode;
    msg->aligned = aligned;
    msg->kick_fire_count = kick_fire_count_;
    status_pub_->publish(std::move(msg));
}

void PathFollowerNode::publishHalt() {
    oxebots_interfaces::msg::RobotCmdData cmd_data;
    cmd_data.id = robot_id_;
    cmd_data.x_velocity = 0.0f;
    cmd_data.y_velocity = 0.0f;
    cmd_data.angular_velocity = 0.0f;
    cmd_data.kick_speed = 0.0f;
    publishCommand(cmd_data, oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT, false);
}

// Gira o robô no lugar até apontar para o alvo pedido (a bola real, para MODE_ALIGN_TO_BALL, ou
// um ângulo fixo, para MODE_ALIGN_TO_ANGLE). Portado de AlignToBallNode: a diferença é que aqui
// roda no timer de 50Hz do controlador em vez de no tick do BT, e é o único a escrever em
// /robot_commands enquanto este modo estiver ativo.
void PathFollowerNode::runAlign(const movement::Coordinate& current_pos, uint8_t mode) {
    double target_angle_deg;
    if (mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_ALIGN_TO_BALL) {
        double dx = last_game_data_->ball.x - current_pos.x;
        double dy = last_game_data_->ball.y - current_pos.y;
        target_angle_deg = std::atan2(dy, dx) * 180.0 / M_PI;
    } else {
        target_angle_deg = last_override_msg_->target_angle * 180.0 / M_PI;
    }

    double heading_deg = current_pos.orientation * 180.0 / M_PI;
    double offset_deg = normalizeAngleDeg(target_angle_deg - heading_deg);
    bool aligned = std::abs(offset_deg) < last_override_msg_->angle_threshold_deg;

    oxebots_interfaces::msg::RobotCmdData cmd_data;
    cmd_data.id = robot_id_;
    cmd_data.x_velocity = 0.0f;
    cmd_data.y_velocity = 0.0f;
    cmd_data.kick_speed = 0.0f;
    if (aligned) {
        cmd_data.angular_velocity = 0.0f;
    } else {
        double offset_rad = offset_deg * M_PI / 180.0;
        double d_ang = this->get_parameter("d_gain_angular").as_double();
        double min_ang = this->get_parameter("min_angular_speed").as_double();
        double max_ang = static_cast<double>(last_override_msg_->max_angular_speed);
        cmd_data.angular_velocity = static_cast<float>(
            movement::applyPdAngularSpeedWithFloor(
                offset_rad, filtered_omega_, last_override_msg_->p_gain, d_ang, min_ang, max_ang));
    }
    if (sanitizeCmd(cmd_data)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Robô %d: comando continha NaN/Inf em runAlign e foi zerado.", robot_id_);
    }

    publishCommand(cmd_data, mode, aligned);

    // Log throttled a 150ms (~10Hz): a 1000ms anterior estava mascarando o problema por
    // "aliasing" — um caso real de alinhamento que nunca convergia (erro ~82° girando sem parar
    // por 9s, confirmado com bola PARADA, não perseguindo alvo em movimento) aparecia no log
    // como um offset "constante" porque a amostragem de 1Hz calhava de cair quase sempre na
    // mesma fase da rotação. Com 150ms dá pra ver ~10 amostras dentro da janela do Timeout de
    // 1.5s e distinguir se é giro contínuo numa direção só (bug de sinal) ou oscilação por
    // ultrapassar o alvo (ganho alto + atraso de dados).
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 150,
        "Robô %d AlignTo(modo=%d): heading=%.1fdeg alvo=%.1fdeg offset=%.1fdeg limite=%.1fdeg alinhado=%s cmd_ang=%.2f",
        robot_id_, mode, heading_deg, target_angle_deg, offset_deg,
        last_override_msg_->angle_threshold_deg, aligned ? "sim" : "nao", cmd_data.angular_velocity);
}

// Máquina de estados do chute, portada de KickBallNode. Enquanto MODE_KICK estiver ativo:
// 1) ADVANCING: avança por kick_advance_delay_ms com kick_speed=0 para vencer inércia e garantir contato;
// 2) FIRING: mantém o avanço + kick_speed por kick_fire_window_ms, incrementa kick_fire_count_ ao terminar
//    a janela, e então segura kKickCooldown antes de aceitar outro pedido — sem isso, um pedido de chute
//    que continue chegando (o leaf reenvia a cada tick enquanto RUNNING) dispararia de novo instantaneamente.
void PathFollowerNode::runKick(const movement::Coordinate& current_pos) {
    auto now = std::chrono::steady_clock::now();
    const int advance_delay_ms = std::max(0, static_cast<int>(
        this->get_parameter("kick_advance_delay_ms").as_int()));
    const int min_contact_ms = std::max(0, static_cast<int>(
        this->get_parameter("kick_min_contact_ms").as_int()));
    const double contact_dist_mm = this->get_parameter("kick_contact_dist_mm").as_double();
    const int fire_window_ms = std::max(1, static_cast<int>(
        this->get_parameter("kick_fire_window_ms").as_int()));

    if (kick_phase_ == KickPhase::IDLE && now >= kick_cooldown_until_) {
        kick_phase_ = (advance_delay_ms > 0) ? KickPhase::ADVANCING : KickPhase::FIRING;
        kick_start_time_ = now;
    }

    if (kick_phase_ == KickPhase::ADVANCING) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - kick_start_time_);
        const double dist = last_game_data_
            ? std::hypot(last_game_data_->ball.x - current_pos.x, last_game_data_->ball.y - current_pos.y)
            : 1e9;
        const bool contact_confirmed = (dist <= contact_dist_mm) && (elapsed.count() >= min_contact_ms);
        if (contact_confirmed || elapsed.count() >= advance_delay_ms) {
            kick_phase_ = KickPhase::FIRING;
            kick_start_time_ = now;
            if (last_game_data_) {
                RCLCPP_INFO(this->get_logger(),
                    "Robô %d: pré-avanço concluído (%lld ms, contato=%s), disparando chute (dist=%.1f mm, vel=%.2f m/s).",
                    robot_id_, static_cast<long long>(elapsed.count()),
                    contact_confirmed ? "sim" : "timeout",
                    dist, last_override_msg_->kick_speed);
            }
        }
    }

    if (kick_phase_ == KickPhase::ADVANCING || kick_phase_ == KickPhase::FIRING) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - kick_start_time_);
        if (kick_phase_ == KickPhase::ADVANCING || elapsed.count() < fire_window_ms) {
            oxebots_interfaces::msg::RobotCmdData cmd_data;
            cmd_data.id = robot_id_;
            cmd_data.kick_speed = (kick_phase_ == KickPhase::FIRING)
                ? last_override_msg_->kick_speed
                : 0.0f;
            // Avançar enquanto chuta, para garantir contato — na direção que o robô está
            // REALMENTE olhando (current_pos.orientation), não em +X global fixo. RobotCmdData
            // usa velocidades em referencial global (mesma convenção do resto deste arquivo, ver
            // vx/vy do seguimento de caminho acima), então +X fixo só empurra "para frente" por
            // coincidência quando o robô já está de frente pro +X — ou seja, só funciona pro time
            // que ataca em direção a +X. Para o time que ataca em -X (opponent_goal_x negativo),
            // empurrava para TRÁS do chute, cancelando o próprio avanço — o chute "completava"
            // (kick_fire_count subia, timer terminava) mas a bola nunca se movia nem um
            // milímetro, mesmo com contato próximo (confirmado em teste: deslocamento=0.0mm em
            // toda tentativa, exclusivo do time amarelo).
            constexpr double kKickAdvanceSpeed = 1.5;
            const double max_lin = this->get_parameter("max_linear_speed").as_double();
            const double min_lin = this->get_parameter("min_linear_speed").as_double();
            const double kick_advance = movement::applyMinMaxLinearSpeed(kKickAdvanceSpeed, min_lin, max_lin);
            cmd_data.x_velocity = static_cast<float>(kick_advance * std::cos(current_pos.orientation));
            cmd_data.y_velocity = static_cast<float>(kick_advance * std::sin(current_pos.orientation));
            cmd_data.angular_velocity = 0.0f;
            clampVelocities(current_pos, cmd_data.x_velocity, cmd_data.y_velocity);
            if (sanitizeCmd(cmd_data)) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Robô %d: comando continha NaN/Inf em runKick e foi zerado.", robot_id_);
            }
            publishCommand(cmd_data, oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK, false);
            return;
        }

        kick_phase_ = KickPhase::IDLE;
        kick_cooldown_until_ = now + kKickCooldown;
        kick_fire_count_++;
    }

    // Fora da janela de disparo (aguardando pedido ou em cooldown): mantém o robô parado.
    oxebots_interfaces::msg::RobotCmdData cmd_data;
    cmd_data.id = robot_id_;
    cmd_data.x_velocity = 0.0f;
    cmd_data.y_velocity = 0.0f;
    cmd_data.angular_velocity = 0.0f;
    cmd_data.kick_speed = 0.0f;
    publishCommand(cmd_data, oxebots_interfaces::msg::RobotMotionOverride::MODE_KICK, false);
}

void PathFollowerNode::applySafetyGate(oxebots_interfaces::msg::RobotCmdData& cmd, uint8_t& active_mode) {
    auto now = std::chrono::steady_clock::now();

    // 1. Regra 3 (Watchdog 500 ms - Capítulo 17.5 e SC-26):
    // Se o controlador não recebe um objetivo (/robot_goal) nem um override (/robot_motion_override)
    // há mais de 500 ms, zera os comandos e informa MODE_HALT no status. Protege contra árvore travada/muda.
    bool watchdog_expired = !has_received_intent_ || (now - last_intent_time_) > kWatchdogTimeout;
    if (watchdog_expired) {
        cmd.x_velocity = 0.0f;
        cmd.y_velocity = 0.0f;
        cmd.angular_velocity = 0.0f;
        cmd.kick_speed = 0.0f;
        active_mode = oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT;
    }

    // 2. Regra 1 (HALT, TIMEOUT ou GameState stale/expirado zera a velocidade - Capítulo 17.5, SC-02 e A8):
    // Se o GameState indica HALT/TIMEOUT ou se o sinal do Game Controller caiu (stale=true ou sem
    // atualização há mais de kGameStateTimeout após ter conectado), o comando é zero (defesa em profundidade).
    if (last_game_state_) {
        const bool gc_expired = (now - last_game_state_time_) > kGameStateTimeout;
        if (last_game_state_->phase == oxebots_interfaces::msg::GameState::PHASE_HALT ||
            last_game_state_->phase == oxebots_interfaces::msg::GameState::PHASE_TIMEOUT ||
            last_game_state_->stale || gc_expired) {
            cmd.x_velocity = 0.0f;
            cmd.y_velocity = 0.0f;
            cmd.angular_velocity = 0.0f;
            cmd.kick_speed = 0.0f;
            active_mode = oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT;
        }
    }

    // 3. Regra 2 (Teto de velocidade por fase e por objetivo - Capítulo 17.5, M03, SC-03 e R-27)
    //    + piso configurável (min_linear_speed / min_angular_speed):
    // O módulo do vetor (vx, vy) é limitado a speed_limit_mps do GameState (0,75 m/s em parada, 1,5 m/s em jogo)
    // e também ao max_speed opcional pedido pelo GoToPoint no último RobotGoal.
    // O teto máximo (e suas exceções: HALT, TIMEOUT, watchdog, STOP, SetMotionLimit, max_speed)
    // sempre prevalece sobre o piso mínimo, e comandos zerados permanecem zerados.
    const bool is_gk = isGoalkeeperLocked();
    const double eff_max_lin = getEffectiveLinearParam("max_linear_speed", "gk_max_linear_speed", is_gk);
    const double eff_min_lin = getEffectiveLinearParam("min_linear_speed", "gk_min_linear_speed", is_gk);
    const double eff_max_ang = getEffectiveAngularParam("max_angular_speed", "gk_max_angular_speed", is_gk);
    const double eff_min_ang = getEffectiveAngularParam("min_angular_speed", "gk_min_angular_speed", is_gk);

    float speed_cap = static_cast<float>(eff_max_lin);
    if (last_game_state_ && last_game_state_->speed_limit_mps > 0.0f) {
        speed_cap = std::min(speed_cap, last_game_state_->speed_limit_mps);
    }
    if (motion_limit_mps_ > 0.0f) {
        speed_cap = std::min(speed_cap, motion_limit_mps_);
    }
    if (target_max_speed_ > 0.0f) {
        speed_cap = std::min(speed_cap, target_max_speed_);
    }
    if (active_mode != oxebots_interfaces::msg::RobotMotionOverride::MODE_HALT) {
        movement::applyMinMaxLinearVector(cmd.x_velocity, cmd.y_velocity, eff_min_lin, speed_cap);

        double ang_cap = eff_max_ang;
        if ((active_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_ALIGN_TO_BALL ||
             active_mode == oxebots_interfaces::msg::RobotMotionOverride::MODE_ALIGN_TO_ANGLE) &&
            last_override_msg_ && last_override_msg_->max_angular_speed > 0.0) {
            ang_cap = static_cast<double>(last_override_msg_->max_angular_speed);
        }
        cmd.angular_velocity = static_cast<float>(
            movement::applyMinMaxAngularSpeed(cmd.angular_velocity, eff_min_ang, ang_cap));
    }

    // 4. Regra 4 (Limite do chute - Capítulo 17.5 e SC-24):
    // kick_speed é limitado a 3,0 m/s para qualquer origem, inclusive folhas legadas que esqueçam de limitar.
    cmd.kick_speed = std::clamp(cmd.kick_speed, 0.0f, 3.0f);
}

void PathFollowerNode::publishCommand(oxebots_interfaces::msg::RobotCmdData cmd_data, uint8_t active_mode, bool aligned) {
    applySafetyGate(cmd_data, active_mode);

    // Sanitiza contra valores não finitos (NaN/Inf)
    auto sanitize = [](float& val) {
        if (!std::isfinite(val)) val = 0.0f;
    };
    sanitize(cmd_data.x_velocity);
    sanitize(cmd_data.y_velocity);
    sanitize(cmd_data.angular_velocity);
    sanitize(cmd_data.kick_speed);

    auto cmd_msg = std::make_unique<oxebots_interfaces::msg::RobotCmd>();
    cmd_msg->robots.push_back(cmd_data);
    cmd_vel_pub_->publish(std::move(cmd_msg));

    if (active_mode != oxebots_interfaces::msg::RobotMotionOverride::MODE_NONE) {
        publishStatus(active_mode, aligned);
    }
}

#ifndef MOVEMENT_CALCULATION_NO_MAIN
int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathFollowerNode>());
    rclcpp::shutdown();
    return 0;
}
#endif
