"""Fix: upstream FAST_LIO ROS 2 processes ONE scan per 100 Hz timer tick. With the lidar at 100 Hz
(aeromaze lio_hz) any backlog from start-up can never drain, so /Odometry stays a constant ~290 ms
behind (measured on the Pi 2026-11-19; 18 ms at 10 Hz input). Drain every ready scan per tick.
Usage: python3 port_drain.py <path/to/laserMapping.cpp>
"""
import re
import sys

path = sys.argv[1]
blank = re.compile(r'^[ \t]+$', re.M)
src = blank.sub('', open(path).read())
if 'AEROMAZE_DRAIN_FIX' in src:
    sys.exit('already patched')

start_anchor = '''    void timer_callback()
    {
        if(sync_packages(Measures))
        {'''
end_anchor = '''
    void map_publish_callback()'''
s = src.find(start_anchor)
e = src.find(end_anchor, s)
if src.count(start_anchor) != 1 or e < 0:
    sys.exit('anchors not found')
body = src[s:e]
# The scan-processing body: returns inside it mean "a scan was consumed".
body = body.replace('    void timer_callback()\n', '    bool process_one_scan()   // AEROMAZE_DRAIN_FIX: was timer_callback\n', 1)
n_ret = body.count('return;')
body = body.replace('return;', 'return true;')
# The body ends with "        }\n    }\n": close the if with return true, then return false.
tail = '        }\n    }\n'
if not body.endswith(tail):
    sys.exit('unexpected end of timer_callback body')
body = body[:-len(tail)] + '''            return true;
        }
        return false;
    }

    // AEROMAZE_DRAIN_FIX: process every ready scan per tick (cap 20 per tick) so a backlog drains.
    void timer_callback()
    {
        for (int i = 0; i < 20 && process_one_scan(); ++i) {}
    }
'''
src = src[:s] + body + src[e:]
open(path, 'w').write(src)
print(f'patched {path} ({n_ret} early returns -> return true)')
