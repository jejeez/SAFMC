Vendored header-only subset of small_gicp (https://github.com/koide3/small_gicp)
Commit: aea131352e0d362d3e579a334c477cfafa5ee5eb (2026-08-12), MIT License.
Only include/ is vendored; the core template API is used directly
(small_gicp::Registration + KdTree + estimate_covariances_omp), NOT the
PCL-compat interface (which requires PCL >= 1.11; ROS Noetic ships 1.10).
