// Copyright 2024 Oxebots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "oxebots_interfaces/msg/game_data.hpp"
#include "oxebots_interfaces/msg/game_state.hpp"
#include "oxebots_interfaces/msg/robot_goal.hpp"
#include "oxebots_interfaces/msg/role_assignment.hpp"
#include "oxebots_interfaces/msg/ssl_geometry_data.hpp"
#include "rclcpp/rclcpp.hpp"

namespace planning
{

/**
 * @enum Tag
 * @brief Represents the state of a node in the D* search process.
 */
enum class Tag
{
    NEW,    ///< Node has never been visited.
    OPEN,   ///< Node is currently in the priority queue (Open List).
    CLOSED  ///< Node has been processed and removed from the Open List.
};

/**
 * @enum HeuristicType
 * @brief Defines the heuristic function used for cost estimation.
 */
enum class HeuristicType
{
    EUCLIDEAN,  ///< Straight line distance (hypot).
    MANHATTAN,  ///< L1 distance (sum of absolute differences).
    DIAGONAL    ///< Octile distance (allows diagonal movement).
};

/**
 * @enum PlannerStatus
 * @brief Result status of a planning request.
 */
enum class PlannerStatus
{
    SUCCESS,            ///< Path found successfully.
    FAILURE,            ///< Failed to find a path (unreachable or timeout).
    INVALID_START_GOAL  ///< Start or Goal inputs are invalid/unset.
};

/**
 * @struct GridCell
 * @brief Represents a discrete coordinate on the occupancy grid.
 */
struct GridCell
{
    int x = 0;  ///< X grid coordinate.
    int y = 0;  ///< Y grid coordinate.

    bool operator==(const GridCell & other) const { return x == other.x && y == other.y; }
    bool operator!=(const GridCell & other) const { return !(*this == other); }
};

/**
 * @struct DStarNode
 * @brief Represents a node in the D* graph.
 * @details Designed to be stored in a flat vector to avoid dynamic allocation overhead.
 */
struct DStarNode
{
    GridCell cell;                 ///< The grid coordinates of this node.
    DStarNode * parent = nullptr;  ///< Pointer to the parent node in the path.
    Tag tag = Tag::NEW;            ///< Current search tag (NEW, OPEN, CLOSED).
    double h = 0.0;                ///< Cost from this node to the Goal (g-value in standard D* Lite).
    double k = 0.0;                ///< Key value (minimum of current h and previous h), used for priority.

    /**
     * @brief Resets the node state for a fresh planning cycle if needed.
     * @note In D*, we typically don't reset everything to preserve search history, but this is used
     * when the map changes drastically or on initialization.
     */
    void reset()
    {
        parent = nullptr;
        tag = Tag::NEW;
        h = 0.0;
        k = 0.0;
    }
};

/**
 * @struct PlannerConfig
 * @brief Configuration parameters for the planner.
 */
struct PlannerConfig
{
    double robot_safety_radius = 0.15;  ///< Radius to pad around obstacles (in meters).
    int occupancy_threshold = 80;       ///< Map cell value (0-100) to consider as an obstacle.
    int max_expansions = 100000;        ///< Maximum number of node expansions before giving up.
    int max_replan_steps = 50000;       ///< Maximum expansions allowed during incremental replanning.
    double sensor_range = 1.0;          ///< Range around the robot to check for map changes (meters).
    HeuristicType heuristic_type = HeuristicType::EUCLIDEAN;  ///< Heuristic function to use.
};

/**
 * @struct PlannerMetrics
 * @brief runtime performance metrics for debugging.
 */
struct PlannerMetrics
{
    std::chrono::microseconds planning_time{0};  ///< Time taken for the last plan/replan.
    int total_expansions = 0;                    ///< Count of nodes processed.
    int path_length = 0;                         ///< Number of waypoints in the resulting path.
    double path_cost = 0.0;                      ///< Total accumulated cost of the path.

    void reset()
    {
        planning_time = std::chrono::microseconds(0);
        total_expansions = 0;
        path_length = 0;
        path_cost = 0.0;
    }
};

/**
 * @class DStarPlanner
 * @brief Core implementation of the D* pathfinding algorithm.
 * @details This class handles map management, cost calculations, and the D* search loop. It uses a
 * flattened node array for cache efficiency and performance.
 */
class DStarPlanner
{
   public:
    /**
     * @brief Constructor.
     * @param resolution Map resolution in meters per cell.
     * @param config Configuration struct.
     * @param logger ROS 2 logger for debug output.
     */
    DStarPlanner(double resolution, const PlannerConfig & config, rclcpp::Logger logger);
    ~DStarPlanner() = default;

    /**
     * @brief Updates the internal occupancy grid.
     * @details Reallocates the graph only if map dimensions change.
     * @param grid Shared pointer to the new occupancy grid message.
     */
    void setOccupancyGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr & grid);

    /**
     * @brief A dynamic obstacle (ally robot or ball) with its own inflation radius.
     * @details A per-obstacle radius lets the ball be padded less than ally robots: big enough
     * for the D* path to bend around it, small enough that a capture point right behind the ball
     * (see CalculateInterceptionNode::kCaptureDistanceMm) doesn't fall inside its own obstacle.
     */
    struct DynamicObstacle
    {
        float x = 0.0f;
        float y = 0.0f;
        double radius_m = 0.0;
        double strict_radius_m = 0.0; ///< Raio (m) que permanece bloqueado mesmo com relax_obstacles_ = true (ex.: R-06 0.5 m da bola).
    };

    /**
     * @brief Updates positions of dynamic obstacles (allies and/or the ball).
     * @param obstacles List of dynamic obstacles, each with its own inflation radius.
     */
    void setDynamicObstacles(const std::vector<DynamicObstacle> & obstacles);

    /**
     * @brief Initializes a new search from Start to Goal.
     * @details Resets the open list and inserts the goal node (search is backward).
     * @param start Start grid coordinates.
     * @param goal Goal grid coordinates.
     */
    void initialize(const GridCell & start, const GridCell & goal);

    /**
     * @brief Executes the planning loop.
     * @return PlannerStatus::SUCCESS if path found, FAILURE otherwise.
     */
    PlannerStatus plan();

    /**
     * @brief Incrementally updates map costs and repairs the path.
     * @details This is the core "D*" feature: handling dynamic map changes without full replanning.
     * @param current_pos Current robot grid position.
     */
    void updateMapAndReplan(const GridCell & current_pos);

    /**
     * @brief Reconstructs the path from Start to Goal by following parent pointers.
     * @param start Start grid coordinates.
     * @param map_origin_x Map origin X in world coordinates.
     * @param map_origin_y Map origin Y in world coordinates.
     * @return nav_msgs::msg::Path The resulting path in world coordinates.
     */
    nav_msgs::msg::Path reconstructPath(const GridCell & start, double map_origin_x, double map_origin_y);


    /**
     * @brief Converts World coordinates to Grid coordinates.
     */
    GridCell worldToGrid(double wx, double wy, double origin_x, double origin_y) const;

    /**
     * @brief Converts Grid coordinates to World coordinates.
     */
    geometry_msgs::msg::PoseStamped gridToWorld(const GridCell & gc, double origin_x, double origin_y) const;

    std::optional<GridCell> getGoal() const { return goal_cell_; }
    GridCell findNearestValidGoal(const GridCell & goal) const;
    void setRelaxObstacles(bool relax) { relax_obstacles_ = relax; }
    const PlannerMetrics & getMetrics() const { return metrics_; }
    void resetMetrics() { metrics_.reset(); }

   private:
    /**
     * @struct OpenListEntry
     * @brief Entry for the priority queue (Open List).
     */
    struct OpenListEntry
    {
        double sort_key;   ///< Primary sort key (f-cost).
        double raw_k;      ///< Secondary sort key (minimum path cost).
        DStarNode * node;  ///< Pointer to the actual node.

        /**
         * @brief Comparator for priority queue (min-heap).
         * @return true if 'this' has higher cost than 'other'.
         */
        bool operator>(const OpenListEntry & other) const;
    };

    // Internal Logic
    double calculateHeuristic(const GridCell & a, const GridCell & b) const;
    double getSiteCost(const GridCell & u) const;
    double getTraversalCost(DStarNode * n1, DStarNode * n2) const;
    std::vector<DStarNode *> getNeighbors(DStarNode * u);
    DStarNode * getNode(int x, int y);

    /**
     * @brief Inserts or updates a node in the Open List.
     * @param node The node to insert.
     * @param h_new The new h-value (path cost).
     */
    void insert(DStarNode * node, double h_new);

    /**
     * @brief Processes the top node in the Open List.
     * @details Expands the node and propagates cost changes to neighbors.
     * @return The raw_k value of the processed node, or -1.0 if list empty.
     */
    double processState();

    /**
     * @brief Marks a node for re-evaluation when cost changes.
     */
    void modifyCost(DStarNode * node);

    // Data
    double resolution_;
    PlannerConfig config_;
    rclcpp::Logger logger_;
    PlannerMetrics metrics_;

    // Map & Graph (Flat vector for performance)
    nav_msgs::msg::OccupancyGrid::SharedPtr current_grid_;
    std::vector<DStarNode> grid_nodes_;  ///< Flat storage for all graph nodes.
    std::vector<bool> dynamic_obstacle_map_; ///< Fast lookup for dynamic obstacles.
    std::vector<bool> strict_dynamic_obstacle_map_; ///< Fast lookup for strict dynamic obstacles (never relaxed, e.g. R-06 ball zone).
    int grid_width_ = 0;
    int grid_height_ = 0;

    // Dynamic Obstacles
    std::vector<GridCell> dynamic_obstacles_;

    // Algorithm State
    std::priority_queue<OpenListEntry, std::vector<OpenListEntry>, std::greater<OpenListEntry>> open_list_;
    std::optional<GridCell> start_cell_;
    std::optional<GridCell> goal_cell_;
    bool relax_obstacles_ = false;
    mutable std::mutex data_mutex_;
};

/**
 * @class DStarPlannerNode
 * @brief ROS 2 Node wrapper for the DStarPlanner.
 * @details Handles ROS communication (subscribers/publishers) and transformation of data.
 */
class DStarPlannerNode : public rclcpp::Node
{
   public:
    DStarPlannerNode();

   private:
    void game_data_callback(const oxebots_interfaces::msg::GameData::SharedPtr msg);
    void goal_callback(const oxebots_interfaces::msg::RobotGoal::SharedPtr msg);
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void geometry_callback(const oxebots_interfaces::msg::SSLGeometryData::SharedPtr msg);

    /**
     * @brief Limites (em metros) da pequena área que este robô não pode invadir.
     * @details Calculado a partir da geometria de campo recebida (ou de um fallback), levando em
     * conta se este robô é o goleiro (que pode entrar na própria área) e o lado do campo.
     * Usado tanto para "desenhar" a parede no grid (map_callback) quanto para clampar o alvo
     * (plan_and_publish), evitando ter a mesma fórmula duplicada em dois lugares.
     */
    struct PenaltyAreaBounds
    {
        double penalty_x = 0.0;      ///< Distância (m) do centro do campo até a borda da área.
        double penalty_y_min = 0.0;  ///< Limite Y inferior (m) da área.
        double penalty_y_max = 0.0;  ///< Limite Y superior (m) da área.
        double pos_margin = 0.0;     ///< Margem extra (m) para a área do lado X positivo.
        double neg_margin = 0.0;     ///< Margem extra (m) para a área do lado X negativo.
        bool block_positive = true;  ///< Bloquear a área do lado X positivo.
        bool block_negative = true;  ///< Bloquear a área do lado X negativo.
    };
    PenaltyAreaBounds computePenaltyAreaBounds();

    rclcpp::Subscription<oxebots_interfaces::msg::SSLGeometryData>::SharedPtr geometry_sub_;
    oxebots_interfaces::msg::SSLGeometryData::SharedPtr last_geometry_;

    /// Lado do campo, ID do goleiro e distância mínima à bola vindos do GameState.
    void game_state_callback(const oxebots_interfaces::msg::GameState::SharedPtr msg);
    void role_callback(const oxebots_interfaces::msg::RoleAssignment::SharedPtr msg);
    bool isGoalkeeperLocked() const;
    rclcpp::Subscription<oxebots_interfaces::msg::GameState>::SharedPtr game_state_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RoleAssignment>::SharedPtr role_sub_;
    std::optional<bool> own_goal_positive_x_;
    int default_goalkeeper_id_ = 0;
    std::optional<uint32_t> active_goalkeeper_id_;
    std::optional<uint32_t> gs_goalkeeper_id_;
    double ball_min_distance_m_ = 0.0;

    /**
     * @brief Timer callback to trigger planning iteration.
     * @details Checks conditions, runs planner, and publishes path.
     */
    void plan_and_publish();

    /**
     * @brief Troca a taxa do planning_timer_ entre normal (planning_rate_hz_) e rápida
     * (planning_rate_hz_close_) conforme a distância robô-bola. Ver comentário completo em
     * updatePlanningRate() na implementação.
     */
    void updatePlanningRate(double ball_dist_m);

    /**
     * @brief Gera um caminho em linha reta até o alvo (sem consultar a grade de obstáculos —
     * a área de penalidade e os outros robôs continuam sem nenhum desvio aqui), usado quando
     * planner_type == PLANNER_STRAIGHT_LINE para a aproximação final do atacante até o ponto de
     * captura logo atrás da bola — situação em que a bola, marcada como obstáculo dinâmico para
     * o D*, ficaria "dentro" da própria margem de segurança do alvo e travaria o replanejamento
     * incremental. Ainda assim, insere um desvio lateral local se a própria bola (que pode ter se
     * movido desde que o ponto de captura foi calculado) ficar no meio do caminho antes do trecho
     * final de aproximação — ver clearance em plan_straight_line().
     */
    void plan_straight_line(const geometry_msgs::msg::Point& target);

    // ROS Handles
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr rviz_path_pub_;
    rclcpp::Subscription<oxebots_interfaces::msg::GameData>::SharedPtr game_data_sub_;
    rclcpp::Subscription<oxebots_interfaces::msg::RobotGoal>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::TimerBase::SharedPtr planning_timer_;

    // Components
    std::unique_ptr<planning::DStarPlanner> planner_;
    nav_msgs::msg::OccupancyGrid::SharedPtr raw_map_data_;
    nav_msgs::msg::OccupancyGrid::SharedPtr last_map_data_;
    void applyMapWithPenaltyBounds(const nav_msgs::msg::OccupancyGrid::SharedPtr& msg);
    std::mutex node_mutex_;

    // State
    std::optional<oxebots_interfaces::msg::RobotGoal::SharedPtr> target_goal_msg_;
    float current_x_ = 0.0f;
    float current_y_ = 0.0f;
    float ball_x_ = 0.0f;
    float ball_y_ = 0.0f;
    int robot_id_ = 0;
    double planning_rate_hz_ = 10.0;
    double planning_rate_hz_close_ = 10.0;
    double close_ball_distance_m_ = 0.4;
    bool fast_replan_active_ = false;
    double ally_safety_radius_m_ = 0.20;
    // Raio (m) mantido livre ao redor do CENTRO da bola no grid do D*. Precisa cobrir raio do
    // robô (~75mm) + raio da bola (~22mm) + margem, senão o D* aprova caminhos que passam perto
    // o bastante do centro da bola para a borda do robô encostar nela mesmo "contornando" —
    // confirmado no log: robô raspando a bola a 60-95mm de distância por >1s durante a Fase 1
    // (D*), enquanto o planner reportava caminho válido o tempo todo. 0.15m ainda fica bem abaixo
    // da distância normal do ponto de pré-chute à bola (~400mm), então não compromete a Fase 1.
    double ball_safety_radius_m_ = 0.15;
    int consecutive_failures_ = 0;
    bool last_plan_ok_ = false;
    bool is_yellow_ = false;
    bool invert_sides_ = false;
};
}  // namespace planning
