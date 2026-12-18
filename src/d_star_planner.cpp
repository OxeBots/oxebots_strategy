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

#include "oxebots_strategy/d_star_planner.h"

#include <algorithm>
#include <iomanip>

namespace planning
{

DStarPlanner::DStarPlanner(double resolution, const PlannerConfig & config, rclcpp::Logger logger)
: resolution_(resolution), config_(config), logger_(logger)
{
    RCLCPP_INFO(logger_, "D* Planner initialized with resolution %.3f m", resolution_);
}

bool DStarPlanner::OpenListEntry::operator>(const OpenListEntry & other) const
{
    // Tie-breaking mechanism for priority queue
    if (std::abs(sort_key - other.sort_key) > 1e-7)
        return sort_key > other.sort_key;
    return raw_k > other.raw_k;
}

void DStarPlanner::setOccupancyGrid(const nav_msgs::msg::OccupancyGrid::SharedPtr & grid)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!grid)
        return;

    // Check if dimensions changed. We only re-allocate if the map size changes.
    // This is crucial for performance to avoid heap fragmentation and allocation overhead.
    bool dim_changed =
      (static_cast<int>(grid->info.width) != grid_width_ || static_cast<int>(grid->info.height) != grid_height_);

    current_grid_ = grid;
    grid_width_ = grid->info.width;
    grid_height_ = grid->info.height;

    // Re-allocate graph ONLY if dimensions change (Avoid heap churn)
    if (dim_changed)
    {
        grid_nodes_.clear();
        grid_nodes_.reserve(grid_width_ * grid_height_);
        dynamic_obstacle_map_.assign(grid_width_ * grid_height_, false);
        strict_dynamic_obstacle_map_.assign(grid_width_ * grid_height_, false);
        for (int y = 0; y < grid_height_; ++y)
        {
            for (int x = 0; x < grid_width_; ++x)
            {
                DStarNode node;
                node.cell = {x, y};
                grid_nodes_.push_back(node);
            }
        }
        RCLCPP_INFO(logger_, "Map resized to %dx%d (%zu nodes allocated)", grid_width_, grid_height_,
                    grid_nodes_.size());
    }
}

void DStarPlanner::setDynamicObstacles(const std::vector<DynamicObstacle> & obstacles)
{
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!current_grid_)
        return;

    // Identificar células que eram obstáculos para limpá-las no D*
    std::vector<GridCell> old_obstacles = dynamic_obstacles_;
    for (const auto & obs : old_obstacles) {
        int idx = obs.y * grid_width_ + obs.x;
        if (idx >= 0 && idx < (int)dynamic_obstacle_map_.size()) {
            dynamic_obstacle_map_[idx] = false;
            strict_dynamic_obstacle_map_[idx] = false;
        }
    }
    dynamic_obstacles_.clear();

    double ox = current_grid_->info.origin.position.x;
    double oy = current_grid_->info.origin.position.y;

    // Converter posições dos obstáculos para células da grade e marcar como obstáculos.
    // Cada obstáculo tem seu próprio raio de inflação (ex: a bola usa um raio bem menor que os
    // aliados, para que o caminho contorne a bola sem bloquear um alvo de captura logo atrás dela).
    for (const auto & obstacle : obstacles)
    {
        GridCell center = worldToGrid(obstacle.x, obstacle.y, ox, oy);
        int radius_cells = std::ceil(obstacle.radius_m / resolution_);

        for (int dx = -radius_cells; dx <= radius_cells; ++dx)
        {
            for (int dy = -radius_cells; dy <= radius_cells; ++dy)
            {
                const double dist_m = std::hypot(dx * resolution_, dy * resolution_);
                if (dist_m > obstacle.radius_m + 1e-6) {
                    continue;
                }
                GridCell cell = {center.x + dx, center.y + dy};
                // Apenas adiciona se estiver dentro dos limites do mapa
                if (cell.x >= 0 && cell.x < grid_width_ && cell.y >= 0 && cell.y < grid_height_) {
                    const int idx = cell.y * grid_width_ + cell.x;
                    dynamic_obstacles_.push_back(cell);
                    dynamic_obstacle_map_[idx] = true;
                    if (obstacle.strict_radius_m > 0.0 && dist_m <= obstacle.strict_radius_m + 1e-6) {
                        strict_dynamic_obstacle_map_[idx] = true;
                    }
                }
            }
        }
    }

    // Notificar o D* sobre as mudanças de custo (tanto as antigas quanto as novas)
    // Isso garante que o caminho seja recalculado se um robô aliado se mover.
    for (const auto & obs : old_obstacles)
    {
        if (auto node = getNode(obs.x, obs.y))
            modifyCost(node);
    }
    for (const auto & obs : dynamic_obstacles_)
    {
        if (auto node = getNode(obs.x, obs.y))
            modifyCost(node);
    }
}

DStarNode * DStarPlanner::getNode(int x, int y)
{
    // Bounds check
    if (x < 0 || y < 0 || x >= grid_width_ || y >= grid_height_)
        return nullptr;
    // Map 2D coordinate to 1D vector index
    return &grid_nodes_[y * grid_width_ + x];
}

double DStarPlanner::calculateHeuristic(const GridCell & a, const GridCell & b) const
{
    double dx = std::abs(a.x - b.x);
    double dy = std::abs(a.y - b.y);

    switch (config_.heuristic_type)
    {
        case HeuristicType::MANHATTAN:
            return dx + dy;
        case HeuristicType::DIAGONAL:
            // Standard Octile distance
            return (dx + dy) + (M_SQRT2 - 2) * std::min(dx, dy);
        default:
            // Euclidean distance with slight tie-breaker to prefer straight paths
            return std::hypot(dx, dy) * 1.2;
    }
}

double DStarPlanner::getSiteCost(const GridCell & u) const
{
    if (!current_grid_)
        return std::numeric_limits<double>::infinity();

    // Bounds check
    if (u.x < 0 || u.y < 0 || u.x >= grid_width_ || u.y >= grid_height_)
        return std::numeric_limits<double>::infinity();

    int idx = u.y * grid_width_ + u.x;

    // Parede de área de pênalti (valor 101): NUNCA pode ser ignorada pela vizinhança do alvo!
    // Exceção para a vizinhança imediata do robô (dist <= 3 células = 15cm) ou quando o próprio
    // robô já iniciou dentro da área (ou em modo relax_obstacles_), aplicando custo alto (25..50)
    // para que o D* sempre planeje a rota mais curta de saída em vez de travar com custo infinito.
    if (current_grid_->data[idx] > 100) {
        if (start_cell_.has_value()) {
            if (std::abs(u.x - start_cell_->x) <= 3 && std::abs(u.y - start_cell_->y) <= 3) {
                return 25.0;
            }
            int start_idx = start_cell_->y * grid_width_ + start_cell_->x;
            if (start_idx >= 0 && start_idx < static_cast<int>(current_grid_->data.size()) &&
                current_grid_->data[start_idx] > 100) {
                return 50.0;
            }
        }
        if (relax_obstacles_) {
            return 50.0;
        }
        return std::numeric_limits<double>::infinity();
    }

    // Célula exata (<= 1) do início ou do alvo sempre navegável para evitar travar na partida/chegada.
    if (start_cell_.has_value() && std::abs(u.x - start_cell_->x) <= 1 && std::abs(u.y - start_cell_->y) <= 1) {
        return 1.0;
    }
    if (goal_cell_.has_value() && std::abs(u.x - goal_cell_->x) <= 1 && std::abs(u.y - goal_cell_->y) <= 1) {
        return 1.0;
    }

    // Check Dynamic Obstacles (bola e aliados) ANTES de liberar a inflação estática do próprio robô:
    // anteriormente, liberar <= 8 células (400mm!) ao redor de goal_cell_ apagava inteiramente o
    // obstáculo da bola (já que o ponto de pré-chute fica a 400mm da bola), fazendo o D* planejar
    // linha reta por cima da bola em vez de dar a volta!
    if (dynamic_obstacle_map_[idx]) {
        if (idx < static_cast<int>(strict_dynamic_obstacle_map_.size()) && strict_dynamic_obstacle_map_[idx]) {
            // Se o próprio robô JÁ iniciou dentro da zona estrita de 500 mm da bola (ex: STOP acionado
            // enquanto o robô disputava a bola na lateral), permite sair com custo alto (40.0) nas
            // células adjacentes ao robô ou sob relax_obstacles_ quando encurralado na parede, sem
            // jamais travar com custo infinito!
            if (start_cell_.has_value()) {
                int s_idx = start_cell_->y * grid_width_ + start_cell_->x;
                bool started_inside_strict = (s_idx >= 0 &&
                    s_idx < static_cast<int>(strict_dynamic_obstacle_map_.size()) &&
                    strict_dynamic_obstacle_map_[s_idx]);
                if (started_inside_strict ||
                    (std::abs(u.x - start_cell_->x) <= 2 && std::abs(u.y - start_cell_->y) <= 2)) {
                    return 40.0;
                }
            }
            return std::numeric_limits<double>::infinity();
        }
        return relax_obstacles_ ? 30.0 : std::numeric_limits<double>::infinity();
    }

    // Ignorar a inflação do próprio robô no mapa estático (/map marca o próprio robô com 3 células)
    if (start_cell_.has_value() && std::abs(u.x - start_cell_->x) <= 3 && std::abs(u.y - start_cell_->y) <= 3) {
        return 1.0;
    }
    if (goal_cell_.has_value() && std::abs(u.x - goal_cell_->x) <= 2 && std::abs(u.y - goal_cell_->y) <= 2) {
        return 1.0;
    }

    // Check Static Map
    if (current_grid_->data[idx] >= config_.occupancy_threshold)
        return relax_obstacles_ ? 30.0 : std::numeric_limits<double>::infinity();

    return 1.0;  // Traversable
}

GridCell DStarPlanner::findNearestValidGoal(const GridCell & goal) const
{
    if (!current_grid_ || grid_width_ <= 0 || grid_height_ <= 0)
        return goal;

    GridCell clamped = {
        std::clamp(goal.x, 0, grid_width_ - 1),
        std::clamp(goal.y, 0, grid_height_ - 1)
    };

    auto is_valid_goal_cell = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= grid_width_ || y >= grid_height_)
            return false;
        int idx = y * grid_width_ + x;
        return current_grid_->data[idx] <= 100;
    };

    if (is_valid_goal_cell(clamped.x, clamped.y))
        return clamped;

    GridCell best = clamped;
    double best_dist_sq = std::numeric_limits<double>::infinity();
    for (int r = 1; r <= 15; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                if (std::abs(dx) != r && std::abs(dy) != r)
                    continue;
                int nx = clamped.x + dx;
                int ny = clamped.y + dy;
                if (is_valid_goal_cell(nx, ny)) {
                    double d2 = static_cast<double>(dx * dx + dy * dy);
                    if (d2 < best_dist_sq) {
                        best_dist_sq = d2;
                        best = {nx, ny};
                    }
                }
            }
        }
        if (std::isfinite(best_dist_sq))
            return best;
    }
    return clamped;
}

double DStarPlanner::getTraversalCost(DStarNode * n1, DStarNode * n2) const
{
    double c1 = getSiteCost(n1->cell);
    double c2 = getSiteCost(n2->cell);

    if (std::isinf(c1) || std::isinf(c2))
        return std::numeric_limits<double>::infinity();

    // Calculate distance multiplier (sqrt(2) for diagonal, 1.0 for cardinal)
    double dist = (n1->cell.x != n2->cell.x && n1->cell.y != n2->cell.y) ? M_SQRT2 : 1.0;
    return ((c1 + c2) / 2.0) * dist;
}

std::vector<DStarNode *> DStarPlanner::getNeighbors(DStarNode * u)
{
    std::vector<DStarNode *> neighbors;
    neighbors.reserve(8);

    // 8-connected grid
    for (int dx = -1; dx <= 1; ++dx)
    {
        for (int dy = -1; dy <= 1; ++dy)
        {
            if (dx == 0 && dy == 0)
                continue;

            if (auto node = getNode(u->cell.x + dx, u->cell.y + dy))
                neighbors.push_back(node);
        }
    }
    return neighbors;
}

void DStarPlanner::insert(DStarNode * node, double h_new)
{
    // Update k value based on node status (D* logic)
    switch (node->tag)
    {
        case Tag::NEW:
            node->k = h_new;
            break;
        case Tag::OPEN:
            node->k = std::min(node->k, h_new);
            break;
        case Tag::CLOSED:
            node->k = std::min(node->h, h_new);
            break;
    }

    node->h = h_new;
    node->tag = Tag::OPEN;

    // Calculate Priority Key: f = k + h_heuristic
    double h_val = start_cell_ ? calculateHeuristic(node->cell, *start_cell_) : 0.0;
    open_list_.push({node->k + h_val, node->k, node});
}

double DStarPlanner::processState()
{
    if (open_list_.empty())
        return -1.0;

    // Lazy Removal: Pop items from PQ until we find a valid one or PQ is empty
    OpenListEntry top;
    do
    {
        if (open_list_.empty())
            return -1.0;
        top = open_list_.top();
        open_list_.pop();
    } while (top.node->tag == Tag::CLOSED || (top.node->tag == Tag::OPEN && std::abs(top.node->k - top.raw_k) > 1e-5));

    DStarNode * x = top.node;
    double k_old = top.raw_k;
    x->tag = Tag::CLOSED;
    metrics_.total_expansions++;

    // RAISE State: The node became more expensive (obstacle appeared)
    if (x->h > k_old + 1e-5)
    {
        for (auto y : getNeighbors(x))
        {
            double cost = getTraversalCost(x, y);
            if (y->tag != Tag::NEW && y->h <= k_old - 1e-5 && x->h > y->h + cost + 1e-5)
            {
                x->parent = y;
                x->h = y->h + cost;
            }
        }
    }

    // NORMAL State: Standard expansion
    if (std::abs(x->h - k_old) <= 1e-5)
    {
        for (auto y : getNeighbors(x))
        {
            double cost = getTraversalCost(x, y);
            bool is_new = (y->tag == Tag::NEW);
            bool parent_cost_mismatch = (y->parent == x && std::abs(y->h - (x->h + cost)) > 1e-5);
            bool shorter_path_found = (y->parent != x && y->h > x->h + cost + 1e-5);

            if (is_new || parent_cost_mismatch || shorter_path_found)
            {
                y->parent = x;
                insert(y, x->h + cost);
            }
        }
    }
    // LOWER / RAISE Propagation
    else
    {
        for (auto y : getNeighbors(x))
        {
            double cost = getTraversalCost(x, y);
            if (y->tag == Tag::NEW || (y->parent == x && std::abs(y->h - (x->h + cost)) > 1e-5))
            {
                y->parent = x;
                insert(y, x->h + cost);
            }
            else if (y->parent != x && y->h > x->h + cost + 1e-5 && x->tag == Tag::CLOSED)
                insert(x, x->h);
            else if (y->parent != x && x->h > y->h + getTraversalCost(y, x) + 1e-5 && y->tag == Tag::CLOSED &&
                     y->h > k_old + 1e-5)
                insert(y, y->h);
        }
    }
    return open_list_.empty() ? -1.0 : open_list_.top().raw_k;
}

void DStarPlanner::modifyCost(DStarNode * node)
{
    // If a closed node is modified, we insert it back into OPEN with its current cost. D* will then
    // pick it up and process the change (RAISE or LOWER).
    if (node->tag == Tag::CLOSED)
        insert(node, node->h);
}

void DStarPlanner::initialize(const GridCell & start, const GridCell & goal)
{
    auto t1 = std::chrono::steady_clock::now();

    // Clear Open List
    while (!open_list_.empty())
        open_list_.pop();

    // Reset Nodes efficiently (avoid reallocating)
    for (auto & node : grid_nodes_)
        node.reset();

    start_cell_ = start;
    goal_cell_ = goal;

    // D* searches backwards from Goal to Start
    if (auto g_node = getNode(goal.x, goal.y))
        insert(g_node, 0.0);

    metrics_.planning_time =
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t1);

    RCLCPP_DEBUG(logger_, "Initialized D* in %ld us. Start(%d,%d) Goal(%d,%d)", metrics_.planning_time.count(), start.x,
                 start.y, goal.x, goal.y);
}

PlannerStatus DStarPlanner::plan()
{
    auto t1 = std::chrono::steady_clock::now();

    if (!start_cell_ || !goal_cell_)
        return PlannerStatus::INVALID_START_GOAL;

    auto s_node = getNode(start_cell_->x, start_cell_->y);

    if (!s_node)
        return PlannerStatus::FAILURE;

    int steps = 0;
    // Process open list until start node is closed (meaning we found a path)
    // or we run out of nodes/expansions.
    while (s_node->tag != Tag::CLOSED && !open_list_.empty() && steps++ < config_.max_expansions)
    {
        processState();
        if (steps % 2000 == 0)
        {
            RCLCPP_DEBUG(logger_, "Planning... %d expansions, cur cost: %.2f", steps, s_node->h);
        }
    }
    auto t2 = std::chrono::steady_clock::now();
    metrics_.planning_time = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);

    if (s_node->tag == Tag::CLOSED && std::isfinite(s_node->h))
    {
        metrics_.path_cost = s_node->h;
        RCLCPP_INFO(logger_, "Path found: %d expansions, cost %.2f after %ld us", steps, s_node->h,
                    metrics_.planning_time.count());
        return PlannerStatus::SUCCESS;
    }

    RCLCPP_WARN(logger_, "Plan failed after %d expansions after %ld us", steps, metrics_.planning_time.count());
    return PlannerStatus::FAILURE;
}

void DStarPlanner::updateMapAndReplan(const GridCell & current_pos)
{
    auto t1 = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!start_cell_)
        return;

    const GridCell prev_start = *start_cell_;
    start_cell_ = current_pos;

    std::vector<DStarNode *> changed;
    int range = static_cast<int>(config_.sensor_range);

    // Se a célula do robô mudou desde o último ciclo, reavalia também a vizinhança [-3, +3]
    // da posição anterior para remover a isenção da pegada antiga do próprio robô no /map.
    if (prev_start.x != current_pos.x || prev_start.y != current_pos.y)
    {
        for (int dx = -3; dx <= 3; ++dx)
        {
            for (int dy = -3; dy <= 3; ++dy)
            {
                auto u = getNode(prev_start.x + dx, prev_start.y + dy);
                if (u)
                    changed.push_back(u);
            }
        }
    }

    // Identify Changed Nodes
    // We scan a window around the robot. In a real system, we'd compare the old map vs new map to
    // only flag actual changes. Here we assume potential changes.
    for (int dx = -range; dx <= range; ++dx)
    {
        for (int dy = -range; dy <= range; ++dy)
        {
            auto u = getNode(current_pos.x + dx, current_pos.y + dy);
            if (!u)
                continue;

            changed.push_back(u);
        }
    }

    // Flag changed nodes for processing
    for (auto n : changed)
        modifyCost(n);

    // Repair Path
    // We only process until the minimum key in OPEN is greater than the start node's cost.
    // This implies that the current path is optimal/valid given the changes.
    auto s_node = getNode(start_cell_->x, start_cell_->y);
    int steps = 0;
    while (!open_list_.empty() && steps++ < config_.max_replan_steps)
    {
        if (open_list_.top().raw_k >= s_node->h)
            break;
        processState();
    }

    auto t2 = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count();

    if (steps > 0)
        RCLCPP_DEBUG(logger_, "Replan: %ld us, %d steps, %zu changed nodes", duration, steps, changed.size());
}

nav_msgs::msg::Path DStarPlanner::reconstructPath(const GridCell & start, double ox, double oy)
{
    nav_msgs::msg::Path path;
    auto current = getNode(start.x, start.y);

    if (!current || std::isinf(current->h))
        return path;

    // Trace back parent pointers from Start -> Goal
    int steps = 0;
    while (current && steps++ < 1000)
    {
        path.poses.push_back(gridToWorld(current->cell, ox, oy));

        if (goal_cell_ && current->cell == *goal_cell_)
            break;

        current = current->parent;
    }
    metrics_.path_length = path.poses.size();

    if (path.poses.empty())
        RCLCPP_WARN(logger_, "Reconstructed path is empty (start: %d,%d)", start.x, start.y);
    return path;
}

GridCell DStarPlanner::worldToGrid(double wx, double wy, double ox, double oy) const
{
    return {static_cast<int>(std::floor((wx - ox) / resolution_)),
            static_cast<int>(std::floor((wy - oy) / resolution_))};
}

geometry_msgs::msg::PoseStamped DStarPlanner::gridToWorld(const GridCell & gc, double ox, double oy) const
{
    geometry_msgs::msg::PoseStamped ps;
    ps.pose.position.x = ox + (gc.x + 0.5) * resolution_;
    ps.pose.position.y = oy + (gc.y + 0.5) * resolution_;
    return ps;
}

DStarPlannerNode::DStarPlannerNode() : Node("d_star_planner_node")
{
    // Helper to declare parameters safely (checks existence first)
    auto safe_param = [&](const std::string & name, auto def) {
        if (!this->has_parameter(name))
            this->declare_parameter(name, def);
        return this->get_parameter(name);
    };

    robot_id_ = safe_param("robot_id", 0).as_int();
    default_goalkeeper_id_ = safe_param("goalkeeper_id", 0).as_int();
    is_yellow_ = safe_param("is_yellow_team", false).as_bool();
    invert_sides_ = safe_param("invert_sides", false).as_bool();
    (void)safe_param("min_linear_speed", 0.0);
    (void)safe_param("min_angular_speed", 0.0);
    planning_rate_hz_ = safe_param("planning_rate_hz", 10.0).as_double();
    // Taxa usada só quando a bola está a close_ball_distance_m_ ou menos do robô: a defasagem
    // entre "detectar contato" (na árvore, via GoToPointNode::ball_contact_threshold_mm) e o
    // robô de fato mudar de rota é dominada pelo período deste timer — a 10Hz (100ms), o robô
    // segue empurrando a bola por vários ciclos antes do D* sequer recalcular. Confirmado em log:
    // robô e bola avançando juntos por 700ms-1s a ~60-70mm de distância constante, com o D*
    // aprovando "Path found" o tempo todo (não é falha de planejamento, é lentidão de replanejar).
    // Perto da bola, sobe pra 4x mais rápido (~40Hz/25ms por padrão) só nesse robô, sem competir
    // com o controlador de velocidade (PathFollowerNode continua sendo o único a publicar
    // /robot_commands, isso só faz o *caminho* que ele segue ficar mais atualizado).
    planning_rate_hz_close_ = safe_param("planning_rate_hz_close", 40.0).as_double();
    close_ball_distance_m_ = safe_param("close_ball_distance_m", 0.4).as_double();

    planning::PlannerConfig config;
    config.robot_safety_radius = safe_param("robot_safety_radius", 0.20).as_double();
    config.occupancy_threshold = safe_param("occupancy_threshold", 80).as_int();
    config.max_expansions = safe_param("max_expansions", 100000).as_int();

    ally_safety_radius_m_ = config.robot_safety_radius;
    // Precisa cobrir raio do robô (~75mm) + raio da bola (~22mm) + margem, senão a borda do robô
    // encosta na bola mesmo "contornando" pelo D* (confirmado no log: robô raspando a bola a
    // 60-95mm de distância por vários segundos, com o planner reportando caminho válido o tempo
    // todo). Ainda precisa ficar menor que CalculateInterceptionNode::kCaptureDistanceMm (o ponto
    // de captura do atacante fica logo atrás da bola), senão o próprio alvo do atacante cai dentro
    // do obstáculo e o D* nunca encontra caminho até ele.
    ball_safety_radius_m_ = safe_param("ball_safety_radius", 0.15).as_double();

    planner_ = std::make_unique<planning::DStarPlanner>(0.05, config, this->get_logger());

    std::string path_topic = "/robot_" + std::to_string(robot_id_) + "/path";
    path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic, 10);
    
    // Tópico para visualização no RViz (acessível para todos os robôs)
    rviz_path_pub_ = create_publisher<nav_msgs::msg::Path>("/robot_" + std::to_string(robot_id_) + "/path_viz", 10);

    // Subscribers with Transient Local QoS for map/goals (latched topics)
    auto qos = rclcpp::QoS(1).transient_local().reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", qos, std::bind(&DStarPlannerNode::map_callback, this, std::placeholders::_1));

    game_data_sub_ = create_subscription<oxebots_interfaces::msg::GameData>(
      "game_data", 10, std::bind(&DStarPlannerNode::game_data_callback, this, std::placeholders::_1));

    goal_sub_ = create_subscription<oxebots_interfaces::msg::RobotGoal>(
      "/robot_goal", qos, std::bind(&DStarPlannerNode::goal_callback, this, std::placeholders::_1));

    geometry_sub_ = create_subscription<oxebots_interfaces::msg::SSLGeometryData>(
    "/field_geometry", qos, std::bind(&DStarPlannerNode::geometry_callback, this, std::placeholders::_1));

    game_state_sub_ = create_subscription<oxebots_interfaces::msg::GameState>(
      "/game_state", qos, std::bind(&DStarPlannerNode::game_state_callback, this, std::placeholders::_1));

    role_sub_ = create_subscription<oxebots_interfaces::msg::RoleAssignment>(
      "/role_assignment", qos, std::bind(&DStarPlannerNode::role_callback, this, std::placeholders::_1));

    planning_timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / planning_rate_hz_)),
                                        std::bind(&DStarPlannerNode::plan_and_publish, this));
}

bool DStarPlannerNode::isGoalkeeperLocked() const
{
    if (active_goalkeeper_id_.has_value()) {
        return static_cast<uint32_t>(robot_id_) == *active_goalkeeper_id_;
    }
    if (gs_goalkeeper_id_.has_value()) {
        return static_cast<uint32_t>(robot_id_) == *gs_goalkeeper_id_;
    }
    return robot_id_ == default_goalkeeper_id_;
}

void DStarPlannerNode::updatePlanningRate(double ball_dist_m)
{
    bool should_be_fast = isGoalkeeperLocked() || (ball_dist_m < close_ball_distance_m_);
    if (should_be_fast == fast_replan_active_)
        return;  // já está na taxa certa, evita recriar o timer todo tick

    fast_replan_active_ = should_be_fast;
    double hz = should_be_fast ? planning_rate_hz_close_ : planning_rate_hz_;
    planning_timer_->cancel();
    planning_timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / hz)),
                                        std::bind(&DStarPlannerNode::plan_and_publish, this));
}

DStarPlannerNode::PenaltyAreaBounds DStarPlannerNode::computePenaltyAreaBounds()
{
    double field_length = 0.0;
    double penalty_depth = 0.0;
    double penalty_width = 0.0;

    if (last_geometry_) {
        field_length = last_geometry_->field.field_length / 1000.0;
        penalty_depth = last_geometry_->field.penalty_area_depth / 1000.0;
        penalty_width = last_geometry_->field.penalty_area_width / 1000.0;
    }

    // "effective_is_yellow" == nosso gol em x positivo. O GameState (GC) acompanha a troca de lados do 2o
    // tempo; is_yellow_/invert_sides_ são só o padrão enquanto ele não chega.
    bool effective_is_yellow = is_yellow_;
    if (invert_sides_) {
        effective_is_yellow = !is_yellow_;
    }
    if (own_goal_positive_x_.has_value()) {
        effective_is_yellow = *own_goal_positive_x_;
    }

    PenaltyAreaBounds bounds;
    if (isGoalkeeperLocked()) {
        // O goleiro pode entrar na própria área, mas não na adversária
        if (effective_is_yellow) {
            bounds.block_positive = false;
        } else {
            bounds.block_negative = false;
        }
    }

    // Margem de 8 cm (0.08 m) na área inimiga e 0 na área aliada (aplicável a ambos os lados)
    constexpr double kAllyAreaMarginM = 0.0;
    constexpr double kEnemyAreaMarginM = 0.08;
    bounds.pos_margin = effective_is_yellow ? kAllyAreaMarginM : kEnemyAreaMarginM;
    bounds.neg_margin = effective_is_yellow ? kEnemyAreaMarginM : kAllyAreaMarginM;

    bounds.penalty_x = (field_length / 2.0) - penalty_depth;
    bounds.penalty_y_min = -penalty_width / 2.0;
    bounds.penalty_y_max = penalty_width / 2.0;
    return bounds;
}

void DStarPlannerNode::applyMapWithPenaltyBounds(const nav_msgs::msg::OccupancyGrid::SharedPtr& msg)
{
    if (!msg || !last_geometry_) return;

    // 1. Criamos uma cópia mutável do mapa para podermos "desenhar" nele
    // sem afetar os mapas dos outros robôs
    auto custom_map = std::make_shared<nav_msgs::msg::OccupancyGrid>(*msg);

    // 2. Criamos a Parede de Vidro, usando os mesmos limites de área usados em plan_and_publish.
    const auto bounds = computePenaltyAreaBounds();

    double res = custom_map->info.resolution;
    double origin_x = custom_map->info.origin.position.x;
    double origin_y = custom_map->info.origin.position.y;
    int width = custom_map->info.width;
    int height = custom_map->info.height;

    bool block_positive = bounds.block_positive;
    bool block_negative = bounds.block_negative;

    // Limites com margem específica por lado (0 na área aliada, 8 cm na área inimiga)
    double pos_safe_x = bounds.penalty_x - bounds.pos_margin;
    double pos_safe_y_min = bounds.penalty_y_min - bounds.pos_margin;
    double pos_safe_y_max = bounds.penalty_y_max + bounds.pos_margin;

    double neg_safe_x = -bounds.penalty_x + bounds.neg_margin;
    double neg_safe_y_min = bounds.penalty_y_min - bounds.neg_margin;
    double neg_safe_y_max = bounds.penalty_y_max + bounds.neg_margin;

    // Varre absolutamente TODAS as células do mapa
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            // Converte de "índice da grade" para "metros reais no campo"
            double world_x = origin_x + (x * res);
            double world_y = origin_y + (y * res);

            // Bloqueia as áreas de pênalti aplicáveis a este robô
            bool in_positive_area = block_positive && (world_x > pos_safe_x && world_y > pos_safe_y_min && world_y < pos_safe_y_max);
            bool in_negative_area = block_negative && (world_x < neg_safe_x && world_y > neg_safe_y_min && world_y < neg_safe_y_max);

            if (in_positive_area || in_negative_area) {
                // O peso 101 diferencia a parede da área de pênalti da inflação comum de robôs (100),
                // garantindo que getSiteCost nunca libere a área mesmo perto do goal_cell_.
                custom_map->data[y * width + x] = 101; 
            }
        }
    }

    // 3. Salva e envia o mapa "grafitado" com as barreiras para o cérebro do D* Planner
    last_map_data_ = custom_map;
    if (planner_) {
        planner_->setOccupancyGrid(last_map_data_);
    }
}

void DStarPlannerNode::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(node_mutex_);
    raw_map_data_ = msg;

    if (!last_geometry_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "D* [Robô %d] Aguardando /field_geometry para aplicar limites de área no mapa...",
            robot_id_);
        return;
    }

    applyMapWithPenaltyBounds(raw_map_data_);
}

void DStarPlannerNode::game_state_callback(const oxebots_interfaces::msg::GameState::SharedPtr msg)
{
    if (!msg) return;
    std::lock_guard<std::mutex> lock(node_mutex_);
    const bool was_gk = isGoalkeeperLocked();
    const bool changed = !own_goal_positive_x_.has_value() || *own_goal_positive_x_ != msg->our_goal_positive_x;
    own_goal_positive_x_ = msg->our_goal_positive_x;
    if (!msg->stale) {
        gs_goalkeeper_id_ = msg->our_goalkeeper_id;
        ball_min_distance_m_ = (msg->ball_min_distance_mm > 0.0f)
            ? static_cast<double>(msg->ball_min_distance_mm) / 1000.0
            : 0.0;
    } else {
        gs_goalkeeper_id_.reset();
        ball_min_distance_m_ = 0.0;
    }
    const bool now_gk = isGoalkeeperLocked();
    // Troca de lados ou mudança dinâmica de goleiro: redesenha as áreas no grid.
    if ((changed || was_gk != now_gk) && raw_map_data_ && last_geometry_) {
        RCLCPP_INFO(get_logger(), "D* [Robô %d]: redesenhando áreas (nosso gol em x %s, goleiro=%s).",
                    robot_id_, msg->our_goal_positive_x ? "positivo" : "negativo",
                    now_gk ? "sim" : "nao");
        applyMapWithPenaltyBounds(raw_map_data_);
    }
    if (was_gk != now_gk) {
        updatePlanningRate(std::hypot(current_x_ - ball_x_, current_y_ - ball_y_));
    }
}

void DStarPlannerNode::role_callback(const oxebots_interfaces::msg::RoleAssignment::SharedPtr msg)
{
    if (!msg) return;
    std::lock_guard<std::mutex> lock(node_mutex_);
    const bool was_gk = isGoalkeeperLocked();
    active_goalkeeper_id_ = msg->goalkeeper_id;
    const bool now_gk = isGoalkeeperLocked();
    if (was_gk != now_gk) {
        RCLCPP_INFO(get_logger(), "D* [Robô %d]: papel de goleiro alterado (%s, gk_id=%u).",
                    robot_id_, now_gk ? "sim" : "nao", msg->goalkeeper_id);
        if (raw_map_data_ && last_geometry_) {
            applyMapWithPenaltyBounds(raw_map_data_);
        }
        updatePlanningRate(std::hypot(current_x_ - ball_x_, current_y_ - ball_y_));
    }
}

void DStarPlannerNode::geometry_callback(const oxebots_interfaces::msg::SSLGeometryData::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(node_mutex_);
    last_geometry_ = msg;
    if (raw_map_data_) {
        applyMapWithPenaltyBounds(raw_map_data_);
    }
}

void DStarPlannerNode::goal_callback(const oxebots_interfaces::msg::RobotGoal::SharedPtr msg)
{
    if (msg->robot_id == robot_id_)
    {
        bool publish_now = false;
        {
            std::lock_guard<std::mutex> lock(node_mutex_);
            target_goal_msg_ = msg;
            consecutive_failures_ = 0;
            publish_now =
                (msg->planner_type == oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE) &&
                (last_map_data_ != nullptr);
        }
        // Linha reta custa microssegundos: publica na hora sem esperar o timer de 10 Hz
        // (elimina até 100 ms de latência nas defesas do goleiro e interceptações diretas).
        if (publish_now) {
            plan_and_publish();
        }
    }
}

void DStarPlannerNode::game_data_callback(const oxebots_interfaces::msg::GameData::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(node_mutex_);
    std::vector<planning::DStarPlanner::DynamicObstacle> obstacles;

    for (const auto & r : msg->robots.allies)
    {
        if (static_cast<int>(r.id) == robot_id_)
        {
            current_x_ = r.x / 1000.0f;
            current_y_ = r.y / 1000.0f;
        }
        else
            obstacles.push_back({r.x / 1000.0f, r.y / 1000.0f, ally_safety_radius_m_});
    }

    // Guardado à parte (não só dentro do vetor de obstáculos do D*) porque plan_straight_line
    // precisa da posição da bola para o desvio local, mesmo quando planner_type é straight_line
    // e a grade de obstáculos do D* nem é consultada.
    ball_x_ = msg->ball.x / 1000.0f;
    ball_y_ = msg->ball.y / 1000.0f;

    // Adiciona a BOLA como um obstáculo dinâmico para TODOS os robôs (inclusive o atacante).
    // Para o atacante isso é seguro porque o CalculateInterceptionNode mira primeiro um ponto de
    // pré-chute a ~400mm atrás da bola (bem fora de ball_safety_radius_m_) usando D*, e só troca
    // para PLANNER_STRAIGHT_LINE na aproximação final (Fase 2), que não consulta esta grade.
    // Quando o GameState exige distância mínima à bola (ex.: 500 mm em STOP ou reinício adversário),
    // infla o raio do obstáculo para ball_min_distance_m_ + 0.08 m (ex.: 0.58 m para R-06).
    // EXCEÇÕES:
    // 1. Cobrador (kicker) em PREPARE_KICKOFF (280 mm) ou PREPARE_PENALTY (300 mm): mantém 0.15 m.
    // 2. Quando a bola está colada na lateral ou linha de fundo e o robô precisa sair/passar pelo
    //    corredor estreito, strict_ball_radius_m fica em max(0.35, ball_min_distance_m_ - 0.08) sob
    //    relax_obstacles_ = true para nunca bloquear completamente a saída do robô em empty_path!
    double effective_ball_min_m = ball_min_distance_m_;
    if (effective_ball_min_m > 0.0 && target_goal_msg_.has_value()) {
        const auto & gp = target_goal_msg_.value()->pose.pose.position;
        const double goal_ball_dist_m = std::hypot(gp.x - ball_x_, gp.y - ball_y_);
        if (goal_ball_dist_m >= ball_safety_radius_m_ &&
            goal_ball_dist_m < effective_ball_min_m + 0.10) {
            effective_ball_min_m = 0.0;
        }
    }
    const double effective_ball_radius_m = (effective_ball_min_m > 0.0)
        ? std::max(ball_safety_radius_m_, effective_ball_min_m + 0.08)
        : ball_safety_radius_m_;
    const double strict_ball_radius_m = (effective_ball_min_m > 0.0) ? effective_ball_min_m : 0.0;
    obstacles.push_back({ball_x_, ball_y_, effective_ball_radius_m, strict_ball_radius_m});

    if (planner_)
        planner_->setDynamicObstacles(obstacles);

    updatePlanningRate(std::hypot(current_x_ - ball_x_, current_y_ - ball_y_));
}

void DStarPlannerNode::plan_straight_line(const geometry_msgs::msg::Point& target)
{
    // Interpola pontos a cada 10cm entre a posição atual e o alvo. Não consulta a grade de
    // obstáculos (aliados/área de penalidade continuam sem desvio aqui), mas insere um desvio
    // lateral local ao redor da BOLA se ela tiver se movido para o meio do caminho: sem isso, se
    // a bola sair da linha bola-gol assumida pela Fase 1 (tocada, ruído de predição) antes do fim
    // da Fase 2, o robô atravessa ela em vez de contornar (relatado como "bate na bola andando de
    // costas", já que a frente do robô mira o gol, não a bola).
    nav_msgs::msg::Path path;
    path.header = last_map_data_->header;

    double dx = target.x - current_x_;
    double dy = target.y - current_y_;
    double dist = std::hypot(dx, dy);

    double via_x = current_x_;
    double via_y = current_y_;
    bool has_via = false;

    // Raio de segurança total (robô + bola + margem). Só se aplica ANTES do trecho final: o
    // próprio alvo (int_cap_x/y) fica de propósito a ~115mm da bola (kCaptureDistanceMm), então
    // fechar essa distância no fim é o objetivo, não um risco de colisão a evitar.
    // Se ball_min_distance_m_ > 0 (ex.: STOP / reinício adversário), respeita o raio expandido,
    // exceto quando o próprio alvo é um slot de cobrador próximo à bola (ex.: kickoff_kicker a 280 mm).
    const double goal_ball_dist_m = std::hypot(target.x - ball_x_, target.y - ball_y_);
    const double effective_ball_min_m =
        (ball_min_distance_m_ > 0.0 && goal_ball_dist_m >= ball_min_distance_m_ + 0.10)
            ? ball_min_distance_m_
            : 0.0;
    const double kClearanceM = (effective_ball_min_m > 0.0)
        ? std::max(0.20, effective_ball_min_m + 0.08)
        : 0.20;

    // O desvio local de bola na linha reta protege atacantes/defensores na aproximação final,
    // mas o goleiro dinâmico quer INTERCEPTAR/BLOQUEAR a bola — nunca desviar dela.
    if (dist > 1e-6 && !isGoalkeeperLocked()) {
        double ux = dx / dist;
        double uy = dy / dist;
        double perp_x = -uy;
        double perp_y = ux;

        double bx = ball_x_ - current_x_;
        double by = ball_y_ - current_y_;

        double along = bx * ux + by * uy;              // projeção da bola sobre a reta
        double safe_along_limit = dist - kClearanceM;   // não desvia perto do próprio alvo
        double clamped_along = std::clamp(along, 0.0, dist);

        double closest_x = current_x_ + ux * clamped_along;
        double closest_y = current_y_ + uy * clamped_along;
        double clearance_dist = std::hypot(ball_x_ - closest_x, ball_y_ - closest_y);

        if (clamped_along < safe_along_limit && clearance_dist < kClearanceM) {
            double side_perp = bx * perp_x + by * perp_y;  // deslocamento lateral (assinado) da bola
            double side = (side_perp >= 0.0) ? -1.0 : 1.0; // empurra o via-point para o lado OPOSTO à bola
            double push = kClearanceM - clearance_dist;
            via_x = closest_x + perp_x * side * push;
            via_y = closest_y + perp_y * side * push;
            has_via = true;
        }
    }

    constexpr double kStepMeters = 0.10;
    auto append_segment = [&](double sx, double sy, double ex, double ey) {
        double sdx = ex - sx;
        double sdy = ey - sy;
        double sdist = std::hypot(sdx, sdy);
        int steps = std::max(1, static_cast<int>(sdist / kStepMeters));
        int start_i = path.poses.empty() ? 0 : 1;  // evita duplicar o ponto de junção
        for (int i = start_i; i <= steps; ++i) {
            double t = static_cast<double>(i) / static_cast<double>(steps);
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = sx + sdx * t;
            pose.pose.position.y = sy + sdy * t;
            pose.pose.orientation.w = 1.0;
            path.poses.push_back(pose);
        }
    };

    if (has_via) {
        append_segment(current_x_, current_y_, via_x, via_y);
        append_segment(via_x, via_y, target.x, target.y);
    } else {
        append_segment(current_x_, current_y_, target.x, target.y);
    }

    path_pub_->publish(path);
    if (rviz_path_pub_) {
        rviz_path_pub_->publish(path);
    }
}

void DStarPlannerNode::plan_and_publish()
{
    std::lock_guard<std::mutex> lock(node_mutex_);
    if (!planner_ || !target_goal_msg_ || !last_map_data_) {
        if (!target_goal_msg_) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "D* aguardando objetivo (/robot_goal)...");
        }
        if (!last_map_data_) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "D* aguardando mapa (map)...");
        }
        return;
    }

    auto origin = last_map_data_->info.origin.position;
    auto target = target_goal_msg_.value()->pose.pose.position;

    // Mesmos limites de área usados para desenhar a parede no grid em map_callback.
    const auto bounds = computePenaltyAreaBounds();

    // Clampar o alvo fora da área positiva se bloqueada (inclusive para PLANNER_STRAIGHT_LINE),
    // ejetando pela menor penetração (X na frente da área, Y nas laterais da área).
    if (bounds.block_positive) {
        double front_x = bounds.penalty_x - bounds.pos_margin;
        double y_min = bounds.penalty_y_min - bounds.pos_margin;
        double y_max = bounds.penalty_y_max + bounds.pos_margin;
        if (target.x > front_x && target.y > y_min && target.y < y_max) {
            double pen_x = target.x - front_x;
            double dist_ymin = target.y - y_min;
            double dist_ymax = y_max - target.y;
            double pen_y = std::min(dist_ymin, dist_ymax);
            bool ball_on_side = (ball_x_ > bounds.penalty_x && std::abs(ball_y_) >= bounds.penalty_y_max * 0.9);
            if (pen_y < pen_x || ball_on_side) {
                target.y = (dist_ymin < dist_ymax) ? y_min : y_max;
            } else {
                target.x = front_x;
            }
        }
    }

    // Clampar o alvo fora da área negativa se bloqueada (inclusive para PLANNER_STRAIGHT_LINE),
    // ejetando pela menor penetração (X na frente da área, Y nas laterais da área).
    if (bounds.block_negative) {
        double front_x = -bounds.penalty_x + bounds.neg_margin;
        double y_min = bounds.penalty_y_min - bounds.neg_margin;
        double y_max = bounds.penalty_y_max + bounds.neg_margin;
        if (target.x < front_x && target.y > y_min && target.y < y_max) {
            double pen_x = front_x - target.x;
            double dist_ymin = target.y - y_min;
            double dist_ymax = y_max - target.y;
            double pen_y = std::min(dist_ymin, dist_ymax);
            bool ball_on_side = (ball_x_ < -bounds.penalty_x && std::abs(ball_y_) >= bounds.penalty_y_max * 0.9);
            if (pen_y < pen_x || ball_on_side) {
                target.y = (dist_ymin < dist_ymax) ? y_min : y_max;
            } else {
                target.x = front_x;
            }
        }
    }

    if (target_goal_msg_.value()->planner_type == oxebots_interfaces::msg::RobotGoal::PLANNER_STRAIGHT_LINE) {
        plan_straight_line(target);
        return;
    }

    // Convert world coordinates to grid coordinates and ensure goal is not inside a 101 cell
    auto s = planner_->worldToGrid(current_x_, current_y_, origin.x, origin.y);
    auto g = planner_->findNearestValidGoal(planner_->worldToGrid(target.x, target.y, origin.x, origin.y));

    auto run_full_plan = [&]() -> bool {
        planner_->setRelaxObstacles(false);
        planner_->initialize(s, g);
        if (planner_->plan() == planning::PlannerStatus::SUCCESS) {
            return true;
        }
        // Fallback: se o corredor ao redor da área estiver estrangulado pela inflação da bola/aliados,
        // relaxa a inflação dinâmica para custo alto (mantendo a área 101 estritamente proibida!)
        // para contornar sem travar com path not found.
        planner_->setRelaxObstacles(true);
        planner_->initialize(s, g);
        bool ok = (planner_->plan() == planning::PlannerStatus::SUCCESS);
        planner_->setRelaxObstacles(false);
        return ok;
    };

    auto cur_goal = planner_->getGoal();
    if (!cur_goal || *cur_goal != g || !last_plan_ok_)
    {
        // New goal received or previous plan failed: full re-initialization
        if (!run_full_plan())
        {
            last_plan_ok_ = false;
            consecutive_failures_++;
            // Só publica empty_path após 3 falhas consecutivas para evitar que um único frame
            // transitório durante troca de célula freie o robô a 0.0 m/s por 1 ciclo.
            if (consecutive_failures_ >= 3) {
                nav_msgs::msg::Path empty_path;
                empty_path.header.stamp = now();
                empty_path.header.frame_id = "map";
                path_pub_->publish(empty_path);
            }
            return;
        }
        last_plan_ok_ = true;
        consecutive_failures_ = 0;
    }
    else
    {
        // Same goal: incremental replanning based on map updates.
        // Não publica empty_path aos 5cm: o PathFollowerNode precisa manter a pose final ativa
        // enquanto termina de alinhar a orientação (target_w_) exigida pelo GoToPointNode.
        planner_->updateMapAndReplan(s);
    }

    auto path = planner_->reconstructPath(s, origin.x, origin.y);
    if (path.poses.empty()) {
        // Se o replanejamento incremental não conseguiu reconstruir o caminho, força um plano completo
        if (run_full_plan()) {
            last_plan_ok_ = true;
            consecutive_failures_ = 0;
            path = planner_->reconstructPath(s, origin.x, origin.y);
        } else {
            last_plan_ok_ = false;
            consecutive_failures_++;
            if (consecutive_failures_ < 3) {
                return;
            }
        }
    } else {
        consecutive_failures_ = 0;
    }
    path.header = last_map_data_->header;
    path_pub_->publish(path);
    if (rviz_path_pub_) {
        rviz_path_pub_->publish(path);
    }
}

}  // namespace planning

#ifndef D_STAR_PLANNER_NO_MAIN
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<planning::DStarPlannerNode>());
    rclcpp::shutdown();
    return 0;
}
#endif
