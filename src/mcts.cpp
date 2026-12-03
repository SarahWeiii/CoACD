#include <array>
#include <exception>
#include <stdint.h>
#include "mcts.h"
#include "process.h"

namespace coacd
{
    Part::Part(Params _params, Model mesh)
    {
        params = _params;
        current_mesh = mesh;
        next_choice = 0;
        ComputeAxesAlignedClippingPlanes(mesh, params.mcts_nodes, available_moves, true);
    }
    Part Part::operator=(const Part &_part)
    {
        params = _part.params;
        current_mesh = _part.current_mesh;
        next_choice = _part.next_choice;
        available_moves = _part.available_moves;

        return (*this);
    }
    Plane Part::get_one_move()
    {
        return available_moves[next_choice++];
    }

    State::State()
    {
        current_cost = 0;
        current_score = INF;
        current_round = 0;
        worst_part_idx = 0;
    }
    State::State(Params _params)
    {
        params = _params;
        terminal_threshold = params.threshold;
        current_cost = 0;
        current_score = INF;
        current_round = 0;
        worst_part_idx = 0;
    }
    State::State(Params _params, Model &_initial_part)
    {
        params = _params;
        terminal_threshold = params.threshold;
        current_score = INF;
        current_round = 0;
        worst_part_idx = 0;
        Part p(params, _initial_part);
        current_costs.push_back(INF); // costs for every part
        current_parts.push_back(p);
        initial_part = _initial_part;
        ori_mesh_area = MeshArea(initial_part);
        ori_mesh_volume = MeshVolume(initial_part);
        Model ch;
        initial_part.ComputeAPX(ch);
        ori_meshCH_volume = MeshVolume(ch);
        current_cost = 0; // accumulated score
    }
    State::State(Params _params, vector<double> &_current_costs, vector<Part> &_current_parts, Model &_initial_part)
    {
        params = _params;
        terminal_threshold = params.threshold;
        current_score = INF;
        current_round = 0;
        current_costs = _current_costs;
        current_parts = _current_parts;
        worst_part_idx = 0;
        initial_part = _initial_part;
        ori_mesh_area = MeshArea(initial_part);
        ori_mesh_volume = MeshVolume(initial_part);
        Model ch;
        initial_part.ComputeAPX(ch);
        ori_meshCH_volume = MeshVolume(ch);
        current_cost = 0;
    }
    State State::operator=(const State &_state)
    {
        params = _state.params;
        terminal_threshold = _state.terminal_threshold;
        current_value = _state.current_value;
        current_cost = _state.current_cost;
        current_score = _state.current_score;
        current_round = _state.current_round;
        current_costs = _state.current_costs;
        current_parts = _state.current_parts;
        worst_part_idx = _state.worst_part_idx;
        initial_part = _state.initial_part;
        ori_mesh_area = _state.ori_mesh_area;
        ori_mesh_volume = _state.ori_mesh_volume;
        ori_meshCH_volume = _state.ori_meshCH_volume;

        return (*this);
    }

    void State::set_current_value(pair<Plane, int> value)
    {
        current_value = value;
    }
    pair<Plane, int> State::get_current_value()
    {
        return current_value;
    }
    void State::set_current_round(int round)
    {
        current_round = round;
    }
    int State::get_current_round()
    {
        return current_round;
    }
    bool State::is_terminal()
    {
        if (current_round >= params.mcts_max_depth || (int)current_parts[worst_part_idx].available_moves.size() == 0)
            return true;
        return false;
    }
    double State::compute_reward()
    {
        current_score = ComputeReward(params, ori_meshCH_volume, current_costs, current_parts, worst_part_idx, ori_mesh_area, ori_mesh_volume);
        return current_score;
    }
    Plane State::one_move(int worst_part_idx)
    {
        return current_parts[worst_part_idx].get_one_move();
    }
    State State::get_next_state_with_random_choice(int inner_threads)
    {
        // choose the mesh with highest score and pick one available move
        Plane cutting_plane = one_move(worst_part_idx);
        Model pos, neg, posCH, negCH;
        double cut_area;
        bool flag = Clip(current_parts[worst_part_idx].current_mesh, pos, neg, cutting_plane, cut_area);
        if (!flag)
        {
            State next_state(params, current_costs, current_parts, initial_part);
            next_state.current_cost = INF;
            next_state.current_round = params.mcts_max_depth;

            return next_state;
        }
        else
        {
            vector<double> _current_costs;
            vector<Part> _current_parts;
            for (int i = 0; i < (int)current_parts.size(); i++)
            {
                if (i != worst_part_idx)
                {
                    _current_costs.push_back(current_costs[i]);
                    _current_parts.push_back(current_parts[i]);
                }
            }
            double cost_pos = 0, cost_neg = 0;
#if defined(_OPENMP)
            // Compute the two independent half-mesh hulls and Rv costs in parallel.
            if (inner_threads >= 2)
            {
                #pragma omp parallel sections num_threads(2)
                {
                    #pragma omp section
                    {
                        pos.ComputeAPX(posCH);
                        cost_pos = ComputeRv(pos, posCH, params.rv_k);
                    }
                    #pragma omp section
                    {
                        neg.ComputeAPX(negCH);
                        cost_neg = ComputeRv(neg, negCH, params.rv_k);
                    }
                }
            }
            else
#endif
            {
                pos.ComputeAPX(posCH);
                neg.ComputeAPX(negCH);
                cost_pos = ComputeRv(pos, posCH, params.rv_k);
                cost_neg = ComputeRv(neg, negCH, params.rv_k);
            }
            Part part_pos(params, pos);
            Part part_neg(params, neg);
            _current_parts.push_back(part_pos);
            _current_parts.push_back(part_neg);
            _current_costs.push_back(cost_pos);
            _current_costs.push_back(cost_neg);

            State next_state(params, _current_costs, _current_parts, initial_part);
            _current_costs.clear();
            _current_parts.clear();

            next_state.current_value = make_pair(cutting_plane, worst_part_idx);
            double single_reward = next_state.compute_reward();
            next_state.current_cost = current_cost + single_reward;
            next_state.current_round = current_round + 1;

            return next_state;
        }
    }

    Node::Node(Params _params)
    {
        params = _params;
        parent = NULL;
        visit_times = 0;
        quality_value = INF;
        // quality_value = 0;
        state = NULL;
    }
    Node::~Node()
    {
        if (state != NULL)
            delete state;
    }
    Node Node::operator=(const Node &_node)
    {
        params = _node.params;
        children = _node.children;
        visit_times = _node.visit_times;
        quality_value = _node.quality_value;
        state = _node.state;
        parent = _node.parent;

        return (*this);
    }
    void Node::set_state(State _state)
    {
        state = new State(params);
        *state = _state;
    }
    State *Node::get_state()
    {
        return state;
    }
    void Node::set_parent(Node *_parent)
    {
        parent = _parent;
    }
    Node *Node::get_parent()
    {
        return parent;
    }
    vector<Node *> Node::get_children()
    {
        return children;
    }
    double Node::get_visit_times()
    {
        return visit_times;
    }
    void Node::set_visit_times(double _visit_times)
    {
        visit_times = _visit_times;
    }
    void Node::visit_times_add_one()
    {
        visit_times += 1;
    }
    void Node::set_quality_value(double _quality_value)
    {
        quality_value = _quality_value;
    }
    double Node::get_quality_value()
    {
        return quality_value;
    }
    void Node::quality_value_add_n(double n)
    {
        quality_value = min(quality_value, n);
    }
    bool Node::is_all_expand()
    {
        State *_state = get_state();
        int current_max_expand_nodes = (int)_state->current_parts[_state->worst_part_idx].available_moves.size();
        return (int)children.size() == current_max_expand_nodes;
    }
    void Node::add_child(Node *sub_node)
    {
        sub_node->set_parent(this);
        children.push_back(sub_node);
    }

    bool clip_by_path(Model &m, double &final_cost, Params &params, Plane &first_plane, vector<Plane> &best_path)
    {
        int worst_idx = 0;
        vector<double> scores;
        vector<Model> parts;
        bool flag;
        double tmp;
        double max_cost;

        Model ch;
        m.ComputeAPX(ch);

        Model pos, neg, posCH, negCH;
        flag = Clip(m, pos, neg, first_plane, tmp);
        if (!flag)
        {
            final_cost = INF;
            return false;
        }
        pos.ComputeAPX(posCH);
        neg.ComputeAPX(negCH);
        double pos_cost = ComputeRv(pos, posCH, params.rv_k);
        double neg_cost = ComputeRv(neg, negCH, params.rv_k);
        scores.push_back(pos_cost);
        scores.push_back(neg_cost);
        parts.push_back(pos);
        parts.push_back(neg);

        if (pos_cost > neg_cost)
            worst_idx = 0;
        else
            worst_idx = 1;

        final_cost = max(pos_cost, neg_cost);
        int N = (int)best_path.size();
        for (int i = 1; i < N; i++)
        {
            Model _pos, _neg, _posCH, _negCH;
            Plane step_plane = best_path[N - 1 - i];
            flag = Clip(parts[worst_idx], _pos, _neg, step_plane, tmp);
            if (!flag)
            {
                final_cost = INF;
                return false;
            }
            _pos.ComputeAPX(_posCH);
            _neg.ComputeAPX(_negCH);
            double _pos_cost = ComputeRv(_pos, _posCH, params.rv_k);
            double _neg_cost = ComputeRv(_neg, _negCH, params.rv_k);

            vector<double> _scores;
            vector<Model> _parts;
            for (int j = 0; j < (int)parts.size(); j++)
            {
                if (j != worst_idx)
                {
                    _scores.push_back(scores[j]);
                    _parts.push_back(parts[j]);
                }
            }
            scores = _scores;
            parts = _parts;
            _scores.clear();
            _parts.clear();

            scores.push_back(_pos_cost);
            scores.push_back(_neg_cost);
            parts.push_back(_pos);
            parts.push_back(_neg);

            max_cost = scores[0];
            worst_idx = 0;
            for (int j = 1; j < (int)scores.size(); j++)
                if (scores[j] > final_cost)
                {
                    worst_idx = j;
                    max_cost = scores[j];
                }

            final_cost += max_cost;
        }
        final_cost /= N;

        return true;
    }

    bool TernaryMCTS(Model &m, Params &params, Plane &bestplane, vector<Plane> &best_path, double best_cost, bool mode, double epsilon, int inner_threads)
    {
        double *bbox = m.GetBBox();
        double interval;
        double minItv = 0.01;
        size_t thres = 10;
        double best_within_three = INF;
        Plane best_plane_within_three;
        double Hmin;

        // Evaluate both ternary-search probe planes in parallel when inner_threads >= 2;
        // clip_by_path copies each plane locally so m and best_path are read-only.
        auto eval_pair = [&](Plane &p1, Plane &p2, double &E1, double &E2) {
#if defined(_OPENMP)
            if (inner_threads >= 2)
            {
                #pragma omp parallel sections num_threads(2)
                {
                    #pragma omp section
                    {
                        clip_by_path(m, E1, params, p1, best_path);
                    }
                    #pragma omp section
                    {
                        clip_by_path(m, E2, params, p2, best_path);
                    }
                }
            }
            else
#endif
            {
                clip_by_path(m, E1, params, p1, best_path);
                clip_by_path(m, E2, params, p2, best_path);
            }
        };

        if (fabs(bestplane.a - 1.0) < 1e-4 || !mode)
        {
            double left, right;
            interval = max(0.01, abs(bbox[0] - bbox[1]) / ((double)params.mcts_nodes + 1));
            if (mode == true)
            {
                left = max(bbox[0] + minItv, -1.0 * bestplane.d - interval);
                right = min(bbox[1] - minItv, -1.0 * bestplane.d + interval);
            }
            else
            {
                left = bbox[0] + minItv;
                right = bbox[1] - minItv;
            }
            if (mode && left > right)
                return false;
            size_t iter = 0;
            double res = 0;
            double res_E = INF;
            bool has_res = false;
            while (left + epsilon < right && iter++ < thres)
            {
                double margin = (right - left) / 3.0;
                double m1 = left + margin;
                double m2 = m1 + margin;
                Plane p1 = Plane(1.0, 0.0, 0.0, -m1), p2 = Plane(1.0, 0.0, 0.0, -m2);

                double E1, E2;
                eval_pair(p1, p2, E1, E2);

                if (E1 < E2)
                {
                    right = m2;
                    res = m1;
                    res_E = E1;
                }
                else
                {
                    left = m1;
                    res = m2;
                    res_E = E2;
                }
                has_res = true;
            }
            Plane tp;
            tp = Plane(1.0, 0.0, 0.0, -res);
            if (has_res)
                Hmin = res_E;
            else
                clip_by_path(m, Hmin, params, tp, best_path);

            if (Hmin < best_cost)
                bestplane = tp;
            if (!mode)
            {
                if (Hmin < best_within_three)
                {
                    best_within_three = Hmin;
                    best_plane_within_three = bestplane;
                }
            }
        }
        if (fabs(bestplane.b - 1.0) < 1e-4 || !mode)
        {
            double left, right;
            interval = max(0.01, abs(bbox[2] - bbox[3]) / ((double)params.mcts_nodes + 1));
            if (mode == true)
            {
                left = max(bbox[2] + minItv, -1.0 * bestplane.d - interval);
                right = min(bbox[3] - minItv, -1.0 * bestplane.d + interval);
            }
            else
            {
                left = bbox[2] + minItv;
                right = bbox[3] - minItv;
            }
            if (mode && left > right)
                return false;
            size_t iter = 0;
            double res = 0;
            double res_E = INF;
            bool has_res = false;
            while (left + epsilon < right && iter++ < thres)
            {
                double margin = (right - left) / 3.0;
                double m1 = left + margin;
                double m2 = m1 + margin;
                Plane p1 = Plane(0.0, 1.0, 0.0, -m1), p2 = Plane(0.0, 1.0, 0.0, -m2);

                double E1, E2;
                eval_pair(p1, p2, E1, E2);
                if (E1 < E2)
                {
                    right = m2;
                    res = m1;
                    res_E = E1;
                }
                else
                {
                    left = m1;
                    res = m2;
                    res_E = E2;
                }
                has_res = true;
            }
            Plane tp;
            tp = Plane(0.0, 1.0, 0.0, -res);
            if (has_res)
                Hmin = res_E;
            else
                clip_by_path(m, Hmin, params, tp, best_path);

            if (Hmin < best_cost)
                bestplane = tp;
            if (!mode)
            {
                if (Hmin < best_within_three)
                {
                    best_within_three = Hmin;
                    best_plane_within_three = bestplane;
                }
            }
        }
        if (fabs(bestplane.c - 1.0) < 1e-4 || !mode)
        {
            double left, right;
            interval = max(0.01, abs(bbox[4] - bbox[5]) / ((double)params.mcts_nodes + 1));
            if (mode == true)
            {
                left = max(bbox[4] + minItv, -1.0 * bestplane.d - interval);
                right = min(bbox[5] - minItv, -1.0 * bestplane.d + interval);
            }
            else
            {
                left = bbox[4] + minItv;
                right = bbox[5] - minItv;
            }
            if (mode && left > right)
                return false;
            size_t iter = 0;
            double res = 0;
            double res_E = INF;
            bool has_res = false;
            while (left + epsilon < right && iter++ < thres)
            {
                double margin = (right - left) / 3.0;
                double m1 = left + margin;
                double m2 = m1 + margin;
                Plane p1 = Plane(0.0, 0.0, 1.0, -m1), p2 = Plane(0.0, 0.0, 1.0, -m2);

                double E1, E2;
                eval_pair(p1, p2, E1, E2);
                if (E1 < E2)
                {
                    right = m2;
                    res = m1;
                    res_E = E1;
                }
                else
                {
                    left = m1;
                    res = m2;
                    res_E = E2;
                }
                has_res = true;
            }
            Plane tp;
            tp = Plane(0.0, 0.0, 1.0, -res);
            if (has_res)
                Hmin = res_E;
            else
                clip_by_path(m, Hmin, params, tp, best_path);

            if (Hmin < best_cost)
                bestplane = tp;
            if (!mode)
            {
                if (Hmin < best_within_three)
                {
                    best_within_three = Hmin;
                    best_plane_within_three = bestplane;
                }
            }
        }
        if (!mode)
        {
            if (best_within_three > INF - 1)
                return false;
            bestplane = best_plane_within_three;
        }

        return true;
    }
    void RefineMCTS(Model &m, Params &params, Plane &bestplane, vector<Plane> &best_path, double best_cost, double epsilon)
    {
        double *bbox = m.GetBBox();
        double downsample;
        double interval = 0.01;
        bool flag;
        if (fabs(bestplane.a - 1.0) < 1e-4)
        {
            double left, right;
            downsample = max(0.01, abs(bbox[0] - bbox[1]) / ((double)params.mcts_nodes + 1));
            left = max(bbox[0] + interval, -1.0 * bestplane.d - downsample);
            right = min(bbox[1] - interval, -1.0 * bestplane.d + downsample);

            double min_cost = INF;
            for (double i = left; i <= right; i += interval)
            {
                double E;
                Plane pl = Plane(1.0, 0.0, 0.0, -i);
                flag = clip_by_path(m, E, params, pl, best_path);
                if (E < best_cost && E < min_cost)
                {
                    min_cost = E;
                    bestplane = pl;
                }
            }
        }
        else if (fabs(bestplane.b - 1.0) < 1e-4)
        {
            double left, right;
            downsample = max(0.01, abs(bbox[2] - bbox[3]) / ((double)params.mcts_nodes + 1));
            left = max(bbox[2] + interval, -1.0 * bestplane.d - downsample);
            right = min(bbox[3] - interval, -1.0 * bestplane.d + downsample);

            double min_cost = INF;
            for (double i = left; i <= right; i += interval)
            {
                double E;
                Plane pl = Plane(0.0, 1.0, 0.0, -i);
                flag = clip_by_path(m, E, params, pl, best_path);
                if (E < best_cost && E < min_cost)
                {
                    min_cost = E;
                    bestplane = pl;
                }
            }
        }
        else if (fabs(bestplane.c - 1.0) < 1e-4)
        {
            double left, right;
            downsample = max(0.01, abs(bbox[4] - bbox[5]) / ((double)params.mcts_nodes + 1));
            left = max(bbox[4] + interval, -1.0 * bestplane.d - downsample);
            right = min(bbox[5] - interval, -1.0 * bestplane.d + downsample);

            double min_cost = INF;
            for (double i = left; i <= right; i += interval)
            {
                double E;
                Plane pl = Plane(0.0, 0.0, 1.0, -i);
                flag = clip_by_path(m, E, params, pl, best_path);
                if (E < best_cost && E < min_cost)
                {
                    min_cost = E;
                    bestplane = pl;
                }
            }
        }
        else
            throw runtime_error("RefineMCTS Error!");
    }

    void ComputeAxesAlignedClippingPlanes(Model &m, const int mcts_nodes, vector<Plane> &planes, bool shuffle)
    {
        double *bbox = m.GetBBox();
        double interval;
        double eps = 1e-6;
        interval = max(0.01, abs(bbox[0] - bbox[1]) / ((double)mcts_nodes + 1));
        for (double i = bbox[0] + max(0.015, interval); i <= bbox[1] - max(0.015, interval) + eps; i += interval)
        {
            planes.push_back(Plane(1.0, 0.0, 0.0, -i));
        }
        interval = max(0.01, abs(bbox[2] - bbox[3]) / ((double)mcts_nodes + 1));
        for (double i = bbox[2] + max(0.015, interval); i <= bbox[3] - max(0.015, interval) + eps; i += interval)
        {
            planes.push_back(Plane(0.0, 1.0, 0.0, -i));
        }
        interval = max(0.01, abs(bbox[4] - bbox[5]) / ((double)mcts_nodes + 1));
        for (double i = bbox[4] + max(0.015, interval); i <= bbox[5] - max(0.015, interval) + eps; i += interval)
        {
            planes.push_back(Plane(0.0, 0.0, 1.0, -i));
        }

        if (shuffle)
        {
            std::shuffle(planes.begin(), planes.end(), coacd::random_engine);
        }
    }

    bool ComputeBestRvClippingPlane(Model &m, Params &params, vector<Plane> &planes, Plane &bestplane, double &bestcost, int inner_threads)
    {
        int n = (int)planes.size();
        if (n == 0)
            return false;
        double H_min = INF;
#if defined(_OPENMP)
        // Parallelize candidate plane evaluation when inner_threads > 1. All three
        // parallel branches perform the final min-cost reduction sequentially in
        // index order (0..n-1) so strict '<' tie-breaking matches the serial loop.
        if (inner_threads > 1 && n > 0)
        {
            struct Cand
            {
                bool valid = false;
                Model pos, neg;
                double h_pos = INF, h_neg = INF;
                double H = INF;
            };
            vector<Cand> cands(n);
            if (inner_threads >= 2 * n && n > 1)
            {
                // Enough threads to parallelize both the n clips and all 2*n half-mesh hulls.
                #pragma omp parallel for num_threads(n) schedule(static, 1)
                for (int i = 0; i < n; i++)
                {
                    double cut_area;
                    if (Clip(m, cands[i].pos, cands[i].neg, planes[i], cut_area) &&
                        !cands[i].pos.points.empty() && !cands[i].neg.points.empty())
                    {
                        cands[i].valid = true;
                    }
                }
                #pragma omp parallel for num_threads(2 * n) schedule(static, 1)
                for (int k = 0; k < 2 * n; k++)
                {
                    int i = k >> 1;
                    if (!cands[i].valid)
                        continue;
                    Model ch;
                    if ((k & 1) == 0)
                    {
                        cands[i].pos.ComputeAPX(ch);
                        cands[i].h_pos = ComputeRv(cands[i].pos, ch, params.rv_k);
                    }
                    else
                    {
                        cands[i].neg.ComputeAPX(ch);
                        cands[i].h_neg = ComputeRv(cands[i].neg, ch, params.rv_k);
                    }
                }
                for (int i = 0; i < n; i++)
                {
                    if (!cands[i].valid)
                        continue;
                    double H = max(cands[i].h_pos, cands[i].h_neg);
                    if (H < H_min)
                    {
                        H_min = H;
                        bestplane = planes[i];
                        bestcost = H;
                    }
                }
            }
            else if (n > 1)
            {
                // Fewer than 2*n threads: parallelize across the n candidate planes,
                // computing each candidate's clip and both half-hulls on one thread.
                #pragma omp parallel for num_threads(std::min(n, inner_threads)) schedule(static, 1)
                for (int i = 0; i < n; i++)
                {
                    double cut_area;
                    if (Clip(m, cands[i].pos, cands[i].neg, planes[i], cut_area) &&
                        !cands[i].pos.points.empty() && !cands[i].neg.points.empty())
                    {
                        Model posCH, negCH;
                        cands[i].pos.ComputeAPX(posCH);
                        cands[i].neg.ComputeAPX(negCH);
                        cands[i].H = ComputeTotalRv(m, cands[i].pos, posCH, cands[i].neg, negCH, params.rv_k, planes[i]);
                        cands[i].valid = true;
                    }
                }
                for (int i = 0; i < n; i++)
                {
                    if (cands[i].valid && cands[i].H < H_min)
                    {
                        H_min = cands[i].H;
                        bestplane = planes[i];
                        bestcost = cands[i].H;
                    }
                }
            }
            else
            {
                // Single candidate plane: clip once, then compute pos/neg hulls in parallel.
                Model pos, neg;
                double cut_area;
                if (Clip(m, pos, neg, planes[0], cut_area) && !pos.points.empty() && !neg.points.empty())
                {
                    double h_pos = INF, h_neg = INF;
                    #pragma omp parallel sections num_threads(2)
                    {
                        #pragma omp section
                        {
                            Model posCH;
                            pos.ComputeAPX(posCH);
                            h_pos = ComputeRv(pos, posCH, params.rv_k);
                        }
                        #pragma omp section
                        {
                            Model negCH;
                            neg.ComputeAPX(negCH);
                            h_neg = ComputeRv(neg, negCH, params.rv_k);
                        }
                    }
                    double H = max(h_pos, h_neg);
                    if (H < H_min)
                    {
                        H_min = H;
                        bestplane = planes[0];
                        bestcost = H;
                    }
                }
            }
            return true;
        }
#endif
        double cut_area;
        bool flag;
        for (int i = 0; i < n; i++)
        {
            Model pos, neg, posCH, negCH;

            flag = Clip(m, pos, neg, planes[i], cut_area);
            double H;
            if (!flag)
                H = INF;
            else
            {
                if (pos.points.size() <= 0 || neg.points.size() <= 0)
                    continue;

                pos.ComputeAPX(posCH);
                neg.ComputeAPX(negCH);

                H = ComputeTotalRv(m, pos, posCH, neg, negCH, params.rv_k, planes[i]);
            }

            if (H < H_min)
            {
                H_min = H;
                bestplane = planes[i];
                bestcost = H;
            }
        }

        return true;
    }

    double ComputeReward(Params &params, double meshCH_v, vector<double> &current_costs, vector<Part> &current_parts, int &worst_part_idx, double ori_mesh_area, double ori_mesh_volume)
    {
        double reward = 0;
        double h_max = 0;
        for (int i = 0; i < (int)current_costs.size(); i++)
        {
            double h = current_costs[i];
            if (h > h_max)
            {
                h_max = h;
                worst_part_idx = i;
            }
            reward += h;
        }

        return h_max;
    }

    Node *tree_policy(Node *node, double initial_cost, bool &flag, int inner_threads)
    {
        while (node->get_state()->is_terminal() == false)
        {
            if (node->is_all_expand())
            {
                node = best_child(node, true, initial_cost);
            }
            else
            {
                Node *sub_node = expand(node, inner_threads);
                return sub_node;
            }
        }

        return node;
    }

    double default_policy(Node *node, Params &params, vector<Plane> &current_path, int inner_threads) // evaluate the quality until the mesh is all cut MAX_ROUND times
    {
        State *original_state = node->get_state();
        State current_state = *original_state;
        double current_state_reward;
        original_state->worst_part_idx = current_state.worst_part_idx;

        while (current_state.is_terminal() == false)
        {
            vector<Plane> planes;
            Plane bestplane;
            double bestcost, cut_area;
            ComputeAxesAlignedClippingPlanes(current_state.current_parts[current_state.worst_part_idx].current_mesh, MCTS_RANDOM_CUT, planes);
            if ((int)planes.size() == 0)
            {
                break;
            }
            ComputeBestRvClippingPlane(current_state.current_parts[current_state.worst_part_idx].current_mesh, params, planes, bestplane, bestcost, inner_threads);

            Model pos, neg, posCH, negCH;
            bool clipf = Clip(current_state.current_parts[current_state.worst_part_idx].current_mesh, pos, neg, bestplane, cut_area);
            if (!clipf)
                throw runtime_error("Wrong MCTS clip proposal!");
            current_path.push_back(bestplane);
            vector<double> _current_costs;
            vector<Part> _current_parts;
            for (int i = 0; i < (int)current_state.current_parts.size(); i++)
            {
                if (i != current_state.worst_part_idx)
                {
                    _current_costs.push_back(current_state.current_costs[i]);
                    _current_parts.push_back(current_state.current_parts[i]);
                }
            }
            pos.ComputeAPX(posCH);
            neg.ComputeAPX(negCH);
            double cost_pos = ComputeRv(pos, posCH, params.rv_k);
            double cost_neg = ComputeRv(neg, negCH, params.rv_k);

            Part part_pos(params, pos);
            Part part_neg(params, neg);
            _current_parts.push_back(part_pos);
            _current_parts.push_back(part_neg);
            _current_costs.push_back(cost_pos);
            _current_costs.push_back(cost_neg);

            current_state.current_costs = _current_costs;
            current_state.current_parts = _current_parts;

            _current_costs.clear();
            _current_parts.clear();

            current_state_reward = current_state.compute_reward();
            current_state.current_cost += current_state_reward;

            current_state.current_round = current_state.current_round + 1;
        }

        return current_state.current_cost / params.mcts_max_depth; // mean
    }

    Node *expand(Node *node, int inner_threads)
    {
        State new_state = node->get_state()->get_next_state_with_random_choice(inner_threads);

        Node *sub_node = new Node(node->params);
        sub_node->set_state(new_state);
        node->add_child(sub_node);

        return sub_node;
    }

    Node *best_child(Node *node, bool is_exploration, double initial_cost)
    {
        double best_score = INF;
        Node *best_sub_node = NULL;

        vector<Node *> children = node->get_children();
        for (int i = 0; i < (int)children.size(); i++)
        {
            double C;
            Node *sub_node = children[i];
            if (is_exploration)
                C = initial_cost / sqrt(2.0);
            else
                C = 0.0;

            double left = sub_node->get_quality_value();
            double right = 2.0 * log(node->get_visit_times()) / sub_node->get_visit_times();
            double score = left - C * sqrt(right);

            if (score < best_score)
            {
                best_sub_node = sub_node;
                best_score = score;
            }
        }

        return best_sub_node;
    }

    void backup(Node *node, double reward, vector<Plane> &current_path, vector<Plane> &best_path)
    {
        vector<Plane> tmp_path;
        int N = (int)current_path.size();
        for (int i = 0; i < N; i++)
            tmp_path.push_back(current_path[N - 1 - i]);

        while (node != NULL)
        {
            if (node->get_state()->current_round == 0 && node->quality_value > reward)
                best_path = tmp_path;
            tmp_path.push_back(node->get_state()->current_value.first);

            node->visit_times_add_one();
            node->quality_value_add_n(reward);
            node = node->parent;
        }

        tmp_path.clear();
    }

    void free_tree(Node *root, int idx)
    {
        if (root->get_children().size() == 0)
        {
            delete root;
            return;
        }

        vector<Node *> children = root->get_children();
        while (idx < (int)children.size())
        {
            free_tree(children[idx++], 0);
        }
        delete root;
        return;
    }

    Node *MonteCarloTreeSearch(Params &params, Node *node, vector<Plane> &best_path, int inner_threads)
    {
        int computation_budget = params.mcts_iteration;
        State *root_state = node->get_state();
        Model initial_mesh = root_state->current_parts[0].current_mesh, initial_ch;
        initial_mesh.ComputeAPX(initial_ch);
        double cost = ComputeRv(initial_mesh, initial_ch, params.rv_k) / params.mcts_max_depth;
        vector<Plane> current_path;

        int iter = 0;
#if defined(_OPENMP)
        auto has_mcts_moves = [&](const double bbox[6]) -> bool {
            const double eps = 1e-6;
            for (int ax = 0; ax < 3; ++ax)
            {
                double lo = bbox[2 * ax], hi = bbox[2 * ax + 1];
                double interval = max(0.01, abs(lo - hi) / ((double)params.mcts_nodes + 1));
                double step = max(0.015, interval);
                if (lo + step <= hi - step + eps)
                    return true;
            }
            return false;
        };

        struct BatchJob
        {
            Node *parent_node = nullptr;
            int move_idx = 0;
            bool clip_ok = false;
            Plane cutting_plane;
            int parent_worst_idx = 0;
            Model pos, neg;
            double cost_pos = 0, cost_neg = 0;
            double single_reward = 0;
            int worst_idx = 0;
            double reward = 0;
            vector<Plane> path;
            vector<array<double, 6>> rollout_bboxes;
            std::exception_ptr exception = nullptr;
        };

        auto eval_parallel_batch = [&](vector<BatchJob> &jobs) {
            const int B = static_cast<int>(jobs.size());
            #pragma omp parallel for num_threads(std::min(B, inner_threads)) schedule(dynamic, 1)
            for (int idx = 0; idx < B; idx++)
            {
                BatchJob &it = jobs[idx];
                try
                {
                State *pstate = it.parent_node->get_state();
                const int pw = pstate->worst_part_idx;
                it.parent_worst_idx = pw;
                it.cutting_plane = pstate->current_parts[pw].available_moves[it.move_idx];
                const Model &src_mesh = pstate->current_parts[pw].current_mesh;

                double cut_area;
                if (!Clip(src_mesh, it.pos, it.neg, it.cutting_plane, cut_area))
                {
                    it.clip_ok = false;
                    it.reward = INF / params.mcts_max_depth;
                    continue;
                }
                it.clip_ok = true;
                Model posCH, negCH;
                it.pos.ComputeAPX(posCH);
                it.neg.ComputeAPX(negCH);
                it.cost_pos = ComputeRv(it.pos, posCH, params.rv_k);
                it.cost_neg = ComputeRv(it.neg, negCH, params.rv_k);

                // Keep pointers to immutable source meshes for untouched parts and owned
                // Models for newly created rollout halves.
                vector<const Model *> cur_meshes;
                std::deque<Model> owned_meshes;
                vector<bool> cur_has_moves;
                vector<double> cur_costs;
                const int n_parent = (int)pstate->current_parts.size();
                cur_meshes.reserve(n_parent + params.mcts_max_depth * 2);
                cur_has_moves.reserve(n_parent + params.mcts_max_depth * 2);
                cur_costs.reserve(n_parent + params.mcts_max_depth * 2);
                for (int j = 0; j < n_parent; j++)
                {
                    if (j != pw)
                    {
                        cur_meshes.push_back(&pstate->current_parts[j].current_mesh);
                        cur_has_moves.push_back(!pstate->current_parts[j].available_moves.empty());
                        cur_costs.push_back(pstate->current_costs[j]);
                    }
                }
                cur_meshes.push_back(&it.pos);
                cur_meshes.push_back(&it.neg);
                cur_has_moves.push_back(has_mcts_moves(it.pos.bbox));
                cur_has_moves.push_back(has_mcts_moves(it.neg.bbox));
                cur_costs.push_back(it.cost_pos);
                cur_costs.push_back(it.cost_neg);

                double h_max = 0;
                int w_idx = 0;
                for (int j = 0; j < (int)cur_costs.size(); j++)
                {
                    if (cur_costs[j] > h_max)
                    {
                        h_max = cur_costs[j];
                        w_idx = j;
                    }
                }
                it.single_reward = h_max;
                it.worst_idx = w_idx;

                int cur_round = pstate->current_round + 1;
                int cur_worst = w_idx;
                double cur_cost = pstate->current_cost + it.single_reward;

                vector<Plane> planes;
                while (cur_round < params.mcts_max_depth && cur_has_moves[cur_worst])
                {
                    Model &worst_mesh = *const_cast<Model *>(cur_meshes[cur_worst]);
                    planes.clear();
                    Plane bestplane;
                    double bestcost, ca;
                    ComputeAxesAlignedClippingPlanes(worst_mesh, MCTS_RANDOM_CUT, planes);
                    if (planes.empty())
                        break;
                    ComputeBestRvClippingPlane(worst_mesh, params, planes, bestplane, bestcost, 1);

                    Model rpos, rneg, rposCH, rnegCH;
                    bool clipf = Clip(worst_mesh, rpos, rneg, bestplane, ca);
                    if (!clipf)
                        throw runtime_error("Wrong MCTS clip proposal!");
                    rpos.ComputeAPX(rposCH);
                    rneg.ComputeAPX(rnegCH);
                    double cp = ComputeRv(rpos, rposCH, params.rv_k);
                    double cn = ComputeRv(rneg, rnegCH, params.rv_k);

                    it.path.push_back(bestplane);
                    array<double, 6> bpos, bneg;
                    std::copy(rpos.bbox, rpos.bbox + 6, bpos.begin());
                    std::copy(rneg.bbox, rneg.bbox + 6, bneg.begin());
                    it.rollout_bboxes.push_back(bpos);
                    it.rollout_bboxes.push_back(bneg);

                    cur_costs.erase(cur_costs.begin() + cur_worst);
                    cur_meshes.erase(cur_meshes.begin() + cur_worst);
                    cur_has_moves.erase(cur_has_moves.begin() + cur_worst);

                    owned_meshes.push_back(std::move(rpos));
                    const Model *p_ptr = &owned_meshes.back();
                    owned_meshes.push_back(std::move(rneg));
                    const Model *n_ptr = &owned_meshes.back();

                    cur_meshes.push_back(p_ptr);
                    cur_meshes.push_back(n_ptr);
                    cur_has_moves.push_back(has_mcts_moves(bpos.data()));
                    cur_has_moves.push_back(has_mcts_moves(bneg.data()));
                    cur_costs.push_back(cp);
                    cur_costs.push_back(cn);

                    double step_h = 0;
                    int next_w = cur_worst;
                    for (int j = 0; j < (int)cur_costs.size(); j++)
                    {
                        if (cur_costs[j] > step_h)
                        {
                            step_h = cur_costs[j];
                            next_w = j;
                        }
                    }
                    cur_worst = next_w;
                    cur_cost += step_h;
                    cur_round++;
                }
                it.reward = cur_cost / params.mcts_max_depth;
                }
                catch (...)
                {
                    it.exception = std::current_exception();
                }
            }
        };

        vector<Plane> replay_moves;
        auto commit_job = [&](BatchJob &it) {
            if (it.exception)
                std::rethrow_exception(it.exception);
            State *pstate = it.parent_node->get_state();
            const int pw = it.parent_worst_idx;
            pstate->current_parts[pw].next_choice++;
            Node *sub_node = new Node(it.parent_node->params);
            if (!it.clip_ok)
            {
                State next_state(pstate->params, pstate->current_costs, pstate->current_parts, pstate->initial_part);
                next_state.current_cost = INF;
                next_state.current_round = params.mcts_max_depth;
                sub_node->set_state(next_state);
                it.parent_node->add_child(sub_node);
                backup(sub_node, it.reward, it.path, best_path);
            }
            else
            {
                vector<double> child_costs;
                vector<Part> child_parts;
                child_costs.reserve(pstate->current_parts.size() + 1);
                child_parts.reserve(pstate->current_parts.size() + 1);
                for (int j = 0; j < (int)pstate->current_parts.size(); j++)
                {
                    if (j != pw)
                    {
                        child_costs.push_back(pstate->current_costs[j]);
                        child_parts.push_back(pstate->current_parts[j]);
                    }
                }
                child_parts.emplace_back(params, std::move(it.pos));
                child_parts.emplace_back(params, std::move(it.neg));
                child_costs.push_back(it.cost_pos);
                child_costs.push_back(it.cost_neg);

                State next_state(params, child_costs, child_parts, pstate->initial_part);
                next_state.current_value = make_pair(it.cutting_plane, pw);
                next_state.current_score = it.single_reward;
                next_state.worst_part_idx = it.worst_idx;
                next_state.current_cost = pstate->current_cost + it.single_reward;
                next_state.current_round = pstate->current_round + 1;

                sub_node->set_state(next_state);
                it.parent_node->add_child(sub_node);

                // Replay the exact RNG shuffles performed by default_policy's Part constructions.
                Model bbox_stub;
                for (const auto &bb : it.rollout_bboxes)
                {
                    std::copy(bb.begin(), bb.end(), bbox_stub.bbox);
                    replay_moves.clear();
                    ComputeAxesAlignedClippingPlanes(bbox_stub, params.mcts_nodes, replay_moves, true);
                }
                backup(sub_node, it.reward, it.path, best_path);
            }
        };

        // Expand all root children in parallel (every root move is guaranteed to be expanded).
        if (inner_threads > 1 && !root_state->is_terminal() && node->children.empty() && root_state->current_parts.size() == 1)
        {
            const int total_moves = (int)root_state->current_parts[0].available_moves.size();
            const int batch = std::min(computation_budget, total_moves);
            if (batch > 1)
            {
                vector<BatchJob> jobs(batch);
                for (int i = 0; i < batch; i++)
                {
                    jobs[i].parent_node = node;
                    jobs[i].move_idx = i;
                }
                eval_parallel_batch(jobs);
                for (int i = 0; i < batch; i++)
                    commit_job(jobs[i]);
                iter = batch;
            }
        }

        // Speculative parallel wave pre-evaluation for depth-1 expansions,
        // committed strictly in exact UCT order with exact RNG replay.
        if (inner_threads >= 4 && iter < computation_budget && !root_state->is_terminal() && node->is_all_expand())
        {
            const double C = cost / sqrt(2.0);
            const int K = static_cast<int>(node->children.size());
            vector<std::unordered_map<int, BatchJob>> cache(K);
            std::unordered_map<Node *, int> child_to_idx;
            child_to_idx.reserve(K * 2);
            for (int j = 0; j < K; j++)
                child_to_idx[node->children[j]] = j;

            auto launch_wave = [&](int required_j, int required_move) {
                const int rem = computation_budget - iter;
                const int wave_target = std::min(rem, inner_threads);
                vector<int> sim_visits(K);
                vector<int> sim_next(K);
                vector<int> max_moves(K);
                vector<bool> can_expand(K);
                for (int j = 0; j < K; j++)
                {
                    Node *ch = node->children[j];
                    State *cs = ch->get_state();
                    sim_visits[j] = ch->visit_times;
                    if (!cs->is_terminal())
                    {
                        const Part &wp = cs->current_parts[cs->worst_part_idx];
                        sim_next[j] = wp.next_choice;
                        max_moves[j] = (int)wp.available_moves.size();
                        can_expand[j] = (sim_next[j] < max_moves[j]);
                    }
                    else
                    {
                        sim_next[j] = 0;
                        max_moves[j] = 0;
                        can_expand[j] = false;
                    }
                }

                vector<BatchJob> jobs;
                vector<pair<int, int>> job_keys;
                jobs.reserve(wave_target);
                job_keys.reserve(wave_target);

                auto try_add = [&](int j, int m) {
                    if (!can_expand[j] || m >= max_moves[j])
                        return false;
                    if (cache[j].find(m) != cache[j].end())
                        return false;
                    BatchJob job;
                    job.parent_node = node->children[j];
                    job.move_idx = m;
                    jobs.push_back(std::move(job));
                    job_keys.emplace_back(j, m);
                    return true;
                };

                int N_sim = node->visit_times;
                if (try_add(required_j, required_move))
                {
                    sim_next[required_j]++;
                    sim_visits[required_j]++;
                    N_sim++;
                }

                int steps = 0;
                const int max_sim_steps = rem * 2;
                while ((int)jobs.size() < wave_target && steps++ < max_sim_steps)
                {
                    const double two_log_N = 2.0 * log((double)N_sim);
                    int best_j = -1;
                    double best_score = INF;
                    for (int j = 0; j < K; j++)
                    {
                        if (!can_expand[j] || sim_next[j] >= max_moves[j])
                            continue;
                        double sc = node->children[j]->quality_value - C * sqrt(two_log_N / sim_visits[j]);
                        if (sc < best_score)
                        {
                            best_score = sc;
                            best_j = j;
                        }
                    }
                    if (best_j < 0)
                        break;
                    int m = sim_next[best_j]++;
                    sim_visits[best_j]++;
                    N_sim++;
                    try_add(best_j, m);
                }

                if (!jobs.empty())
                {
                    eval_parallel_batch(jobs);
                    for (size_t k = 0; k < jobs.size(); ++k)
                        cache[job_keys[k].first].emplace(job_keys[k].second, std::move(jobs[k]));
                }
            };

            while (iter < computation_budget)
            {
                Node *c = best_child(node, true, cost);
                State *cs = c->get_state();
                auto child_it = child_to_idx.find(c);
                if (child_it != child_to_idx.end() && !cs->is_terminal() && !c->is_all_expand())
                {
                    int cj = child_it->second;
                    int m = cs->current_parts[cs->worst_part_idx].next_choice;
                    auto it = cache[cj].find(m);
                    if (it == cache[cj].end())
                    {
                        launch_wave(cj, m);
                        it = cache[cj].find(m);
                    }
                    if (it != cache[cj].end())
                    {
                        commit_job(it->second);
                        cache[cj].erase(it);
                        iter++;
                        continue;
                    }
                }
                current_path.clear();
                bool flag = false;
                Node *expand_node = tree_policy(node, cost, flag, inner_threads);
                double reward = default_policy(expand_node, params, current_path, inner_threads);
                backup(expand_node, reward, current_path, best_path);
                iter++;
            }
        }
#endif

        for (; iter < computation_budget; iter++)
        {
            current_path.clear();
            bool flag = false;
            Node *expand_node = tree_policy(node, cost, flag, inner_threads);
            double reward = default_policy(expand_node, params, current_path, inner_threads);
            backup(expand_node, reward, current_path, best_path);
        }
        Node *best_next_node = best_child(node, false);

        return best_next_node;
    }
}