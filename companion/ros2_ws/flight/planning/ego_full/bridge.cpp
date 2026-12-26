// SPDX-License-Identifier: GPL-3.0-or-later
// 同一进程按请求依次重建占据，直接调用本项目 EGO 管理器。没有执行器连接。
#include <ego_planner/planner_manager.h>
#include <chrono>
#include <cstdio>
#include <vector>
#include <unistd.h>

namespace {
using Vec = Eigen::Vector3d;
using Manager = ego_planner::EGOPlannerManager;
using Clock = std::chrono::steady_clock;
constexpr double step = .06, floorZ = 1.56;
constexpr int nx = 500, ny = 300, nz = 24;
constexpr double budget = .055;
constexpr int maxInput = 65536;

auto makeNode() {
    rclcpp::NodeOptions opts;
    opts.start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false);
    for (auto kv : std::vector<std::pair<const char*, double>>{
        {"grid_map/resolution", step}, {"grid_map/ground_height", floorZ},
        {"grid_map/map_size_x", nx*step}, {"grid_map/map_size_y", ny*step}, {"grid_map/map_size_z", nz*step},
        {"grid_map/local_update_range_x", 5.}, {"grid_map/local_update_range_y", 5.},
        {"grid_map/local_update_range_z", 1.}, {"grid_map/obstacles_inflation", 0.},
        {"grid_map/fx", 23.835}, {"grid_map/fy", 31.78}, {"grid_map/cx", 15.5}, {"grid_map/cy",15.5},
        {"grid_map/min_ray_length",.03},{"grid_map/max_ray_length",2.30},
        {"grid_map/depth_filter_maxdist",2.30}, {"grid_map/k_depth_scaling_factor",1000.},
        {"manager/compute_budget_s", budget}, {"manager/start_velocity_tolerance", .20},
        {"manager/max_vel",2.56}, {"manager/max_acc",3.6}, {"manager/max_jerk",8.},
        {"manager/control_points_distance", .24}, {"manager/planning_horizon",5.},
        {"manager/feasibility_tolerance",0.},
        {"optimization/lambda_smooth",1.}, {"optimization/lambda_collision",1.},
        {"optimization/lambda_feasibility",.10}, {"optimization/lambda_fitness",1.},
        {"optimization/dist0",.15}, {"optimization/max_vel",2.56}, {"optimization/max_acc",3.6}})
        opts.append_parameter_override(kv.first,kv.second);
    opts.append_parameter_override("optimization/full_path_collision_check",true);
    opts.append_parameter_override("grid_map/skip_pixel",2);
    return std::make_shared<rclcpp::Node>("bb_ego_local",opts);
}

// 输入为外部传感器和预测器给出的阻挡高度内采样点。按等高绕行用整列占据，
// 不允许优化器穿过薄障碍的上下盲区。每个栅格只写一次。
void occupy(GridMap &map, const std::vector<Vec>& points, double radius) {
    map.resetBuffer();
    std::vector<unsigned char> seen(nx*ny,0);
    const auto org = map.getOrigin();
    const int cells = int(std::ceil(radius/step))+1;
    for(const auto &p : points) {
        if(!p.allFinite() || std::abs(p.x())>18. || std::abs(p.y())>12.) continue;
        Eigen::Vector3i idx;
        map.posToIndex(p,idx);
        for(int u=std::max(0,idx.x()-cells); u<=std::min(nx-1,idx.x()+cells); ++u)
            for(int v=std::max(0,idx.y()-cells); v<=std::min(ny-1,idx.y()+cells); ++v) {
                if(seen[u*ny+v]) continue;
                Vec q(org.x()+(u+.5)*step,org.y()+(v+.5)*step,floorZ+.5*step);
                if((q-p).head<2>().squaredNorm()>radius*radius) continue;
                seen[u*ny+v]=1;
                for(int z=0;z<nz;++z,q.z()+=step) map.setOccupied(q);
            }
    }
}

void run(FILE *out) {
    auto node=makeNode();
    Manager manager;
    manager.initPlanModules(node,std::make_shared<ego_planner::PlanningVisualization>(node));
    auto& map=*manager.grid_map_;
    fprintf(out,"READY\n");
    fflush(out);
    int count;
    while (std::cin >> count) {
        if(count < 0 || count>maxInput) return;
        Vec start,vel,goal;
        double vmax,amax,radius;
        if(!(std::cin >> start.x() >> start.y() >> start.z() >> vel.x() >> vel.y() >> vel.z()
             >> goal.x() >> goal.y() >> goal.z() >> vmax >> amax >> radius)) return;
        if(std::cin.get()!='\n') return;
        std::vector<Vec> points(count);
        for(Vec& p: points)
            if(!std::cin.read(reinterpret_cast<char*>(p.data()),3*sizeof(double))) return;
        const auto begin=Clock::now();
        auto elapsed = [&](){return std::chrono::duration<double>(Clock::now()-begin).count();};
        manager.pp_.max_vel_=vmax;
        manager.pp_.max_acc_=amax;
        occupy(map,points,radius);
        int attempts=0;
        const char *reason=nullptr;
        if(map.getInflateOccupancy(start)!=0) reason="start";
        else if(map.getInflateOccupancy(goal)!=0) reason="goal";
        else if((goal-start).norm()<.2) reason="near";
        else {
            manager.beginPlanningCycle();
            // 首选 24 cm 间隔。失败时改变样条初始离散化，全部候选共用一个预算；
            // 始终保留实测起速、终点、控制约束、占据与原规划器的全轨迹扫掠检查。
            for(double spacing : {.24,.31,.19,.27,.36,.16,.22,.34}) {
                if(manager.planningBudgetExpired()) break;
                ++attempts;
                manager.pp_.ctrl_pt_dist=spacing;
                reason="rejected";
                if(!manager.reboundReplan(start,vel,Vec::Zero(),goal,Vec::Zero(),true,false)) continue;
                const auto endpoint = manager.local_data_.position_traj_.evaluateDeBoorT(manager.local_data_.duration_);
                if((goal-endpoint).norm()<=.08) {
                    reason=nullptr;
                    break;
                }
                reason="endpoint";
            }
            if(manager.planningBudgetExpired()) reason="timeout";
        }
        std::cerr<<"BB_EGO attempts="<<attempts<<" status="<<(reason?reason:"ok")<<std::endl;
        auto &traj=manager.local_data_;
        if(reason || !(traj.duration_>0. && traj.duration_<=60.)) {
            fprintf(out,"0 %s %.8g\n",reason?reason:"duration",elapsed());
        } else {
            const int n=int(std::ceil(traj.duration_/.04))+1;
            std::vector<double> rows;
            rows.reserve(n*10);
            for(int i=0;i<n;++i) {
                const double time=std::min(.04*i,traj.duration_);
                rows.push_back(time);
                for(auto *curve:{&traj.position_traj_,&traj.velocity_traj_,&traj.acceleration_traj_}) {
                    Vec q=curve->evaluateDeBoorT(time);
                    rows.insert(rows.end(),q.data(),q.data()+3);
                }
            }
            fprintf(out,"%d %d %.8g\n",n,traj.traj_id_,elapsed());
            fwrite(rows.data(),sizeof(double),rows.size(),out);
        }
        if(fflush(out)) return;
    }
}
}

int main() {
    // EGO 自带 printf、ROS 和 cout 日志都重定向至 stderr，避免混入协议。
    FILE *out=fdopen(dup(STDOUT_FILENO),"wb");
    if(!out || dup2(STDERR_FILENO,STDOUT_FILENO)<0) return 2;
    rclcpp::init(0,nullptr);
    run(out);
    rclcpp::shutdown();
    fclose(out);
}
