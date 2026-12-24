#include <rclcpp/rclcpp.hpp>

#include "finenav_core/algo_register_macros.hpp"
#include "finenav_ndt_hierarchical_map/ndt_hierarchical_map.hpp"
#include "finenav_rotate_shim/rotate_shim.hpp"
#include "ndt_local_mppi_view/ndt_local_mppi_view.hpp"

namespace finenav::demo {

// Lightweight RotateShim WorldView backed by NdtLocalMppiView (supports 6-stage sparse mode).
class NdtRotateWorldView final : public finenav::RotateShim::IWorldView {
public:
    using ConfigType = ndt_local_mppi::NdtLocalMppiView::ConfigType;
    using Context = finenav::core::PlanningContext<finenav::RotateShim>;

    NdtRotateWorldView(rclcpp::Node::SharedPtr node,
                       const finenav::hierarchical::NdtHierarchicalMap& map)
        : mppi_view_(std::move(node), map) {}

    void configure(const ConfigType& cfg) { mppi_view_.configure(cfg); }

    void prepare(const Context& ctx) {
        finenav::core::InputTrajectoryT<finenav_mppi_SE2::MPPISE2> empty_traj{};
        ndt_local_mppi::NdtLocalMppiView::Context mppi_ctx{ctx.robot_state, empty_traj};
        mppi_view_.prepare(mppi_ctx);
    }

    bool isCollision(double x, double y, double yaw) const override {
        return mppi_view_.isCollision(static_cast<float>(x),
                                      static_cast<float>(y),
                                      static_cast<float>(yaw));
    }

private:
    ndt_local_mppi::NdtLocalMppiView mppi_view_;
};

}  // namespace finenav::demo

namespace ndt_rotate_world_view = ndt_local_mppi_view;

FINENAV_REGISTER_WORLDVIEW(
    finenav::demo::NdtRotateWorldView,
    ndt_rotate_world_view,
    finenav::RotateShim,
    finenav::hierarchical::NdtHierarchicalMap)
