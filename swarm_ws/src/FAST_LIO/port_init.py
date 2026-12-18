"""Port aeromaze's multi-frame map initialisation (INIT_FRAMES_CONFIG.md) into FAST_LIO ROS 2.

Upstream builds the initial ikd-tree from ONE scan (~2000 points at 100 Hz) and starts EKF matching
right away. The sparse first map left the early attitude/gravity estimate unsettled: on the bench
(2026-11-19, drone still) the gravity-aligned map frame came up 1-6 deg tilted and z settled
3-36 cm off. aeromaze accumulates initialization/init_time_s (0.5 s in its mid360.yaml) of scans
and builds the ikd-tree from all of them. Usage: python3 port_init.py <path/to/laserMapping.cpp>
"""
import re
import sys

path = sys.argv[1]
blank = re.compile(r'^[ \t]+$', re.M)
src = blank.sub('', open(path).read())
if 'AEROMAZE_INIT_PORT' in src:
    sys.exit('already patched')


def sub(old, new):
    global src
    old = blank.sub('', old)
    if src.count(old) != 1:
        sys.exit(f'anchor found {src.count(old)} times:\n{old[:200]}')
    src = src.replace(old, new)


sub('#define INIT_TIME           (0.1)\n',
    'double INIT_TIME = 0.5;   // AEROMAZE_INIT_PORT: initialization/init_time_s (upstream: fixed 0.1)\n')
sub('''            if(ikdtree.Root_Node == nullptr)
            {
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                return true;
            }''', '''            if(ikdtree.Root_Node == nullptr)
            {
                // AEROMAZE_INIT_PORT: collect INIT_TIME of scans, then build the ikd-tree from all of them.
                static PointCloudXYZI::Ptr init_feats_buffer(new PointCloudXYZI());
                if(feats_down_size > 5)
                {
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    *init_feats_buffer += *feats_down_world;
                }
                if ((Measures.lidar_beg_time - first_lidar_time) >= INIT_TIME && init_feats_buffer->size() > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    ikdtree.Build(init_feats_buffer->points);
                    RCLCPP_INFO(this->get_logger(), "Initial map built from %zu points (%.2f s of scans)",
                                init_feats_buffer->size(), INIT_TIME);
                    init_feats_buffer->clear();
                }
                return true;
            }''')
sub('''        this->declare_parameter<bool>("publish.vision_pose_en", true);
''', '''        this->declare_parameter<bool>("publish.vision_pose_en", true);
        this->declare_parameter<double>("initialization.init_time_s", 0.5);   // AEROMAZE_INIT_PORT
''')
sub('''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
''', '''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
        this->get_parameter("initialization.init_time_s", INIT_TIME);   // AEROMAZE_INIT_PORT
''')
open(path, 'w').write(src)
print('patched', path)
