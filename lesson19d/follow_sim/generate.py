"""Generate self-contained local SDF assets and one-way bridge maps."""
from pathlib import Path
from math import pi
import json
import yaml
from apps.interactive_robot_sim.worlds import LAYOUTS, scene, disk, FOLLOWER, TARGET

ROOT = Path(__file__).parent
NAMES = ['empty', 'single', 'multiple', 'narrow', 'moving', 'occlusion']


def plugin(file, cls, fields=''):
    return f'<plugin filename="gz-sim-{file}-system" name="gz::sim::systems::{cls}">{fields}</plugin>'


def cylinder(r, h):
    return f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'


def shape(geom, color, z=0, mu=1., name='body'):
    part = f'<pose>0 0 {z} 0 0 0</pose><geometry>{geom}</geometry>'
    return f"""<collision name="{name}">{part}<surface><friction><ode><mu>{mu}</mu>
    <mu2>{mu}</mu2></ode></friction></surface></collision>
    <visual name="{name}_visual">{part}<material><ambient>{color} 1</ambient>
    <diffuse>{color} 1</diffuse></material></visual>"""


def inertia(m, r, h):
    a, b = m*(3*r*r+h*h)/12, m*r*r/2
    return f'<inertial><mass>{m}</mass><inertia><ixx>{a}</ixx><iyy>{a}</iyy><izz>{b}</izz></inertia></inertial>'


def odom(n):
    return plugin('odometry-publisher', 'OdometryPublisher', f"""
    <odom_frame>world</odom_frame><robot_base_frame>{n}/base_link</robot_base_frame>
    <odom_publish_frequency>50</odom_publish_frequency><odom_topic>/{n}/odom</odom_topic>
    <tf_topic>/{n}/tf</tf_topic><dimensions>2</dimensions>""")


def robot(n, r, h, color):
    # Model origin on ground. Wheel axle 60 mm above ground.
    z = .09+h/2
    xml = f"""<model name="{n}"><link name="base_link"><pose>0 0 {z} 0 0 0</pose>
    {inertia(4,r,h)}{shape(cylinder(r,h),color)}
    <visual name="nose"><pose>{r*.7} 0 {h/2+.003} 0 0 0</pose>
    <geometry><box><size>.105 .075 .006</size></box></geometry>
    <material><ambient>.08 .10 .18 1</ambient></material></visual>
    <sensor name="bumper" type="contact"><always_on>true</always_on><update_rate>50</update_rate>
    <topic>/{n}/contacts</topic><contact><collision>body</collision></contact></sensor>"""
    for i, x in enumerate([-.12, .12]):
        xml += f"""<collision name="caster{i}"><pose>{x} 0 {.025-z} 0 0 0</pose>
        <geometry><sphere><radius>.025</radius></sphere></geometry>
        <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>"""
    if n == 'follower':
        xml += f"""<sensor name="scan" type="gpu_lidar"><topic>/follower/scan</topic>
        <pose>0 0 {.28-z} 0 0 0</pose><gz_frame_id>follower/laser</gz_frame_id>
        <update_rate>10</update_rate><always_on>true</always_on>
        <lidar><scan><horizontal><samples>36</samples><resolution>1</resolution>
        <min_angle>{-pi}</min_angle><max_angle>{pi}</max_angle></horizontal></scan>
        <range><min>.05</min><max>6</max><resolution>.001</resolution></range></lidar></sensor>"""
    else:
        for view, yaw in [('front',0), ('rear',pi)]:
            xml += f"""<sensor name="{view}" type="camera">
              <topic>/target/{view}</topic><pose>0 0 {.42-z} 0 .21 {yaw}</pose>
              <update_rate>8</update_rate><camera><horizontal_fov>1.55</horizontal_fov>
              <image><width>320</width><height>180</height><format>R8G8B8</format></image>
              <clip><near>.28</near><far>18</far></clip></camera></sensor>"""
    xml += '</link>' 
    for side, y in [('left', .15), ('right', -.15)]:
        xml += f"""<link name="{side}"><pose>0 {y} .06 {-pi/2} 0 0</pose>
        {inertia(.25,.06,.035)}{shape(cylinder(.06,.035),'.08 .10 .14',mu=1.2)}</link>
        <joint name="{side}_joint" type="revolute"><parent>base_link</parent>
        <child>{side}</child><axis><xyz expressed_in="__model__">0 1 0</xyz></axis></joint>"""
    xml += plugin('diff-drive', 'DiffDrive', f"""
    <left_joint>left_joint</left_joint><right_joint>right_joint</right_joint>
    <wheel_separation>.30</wheel_separation><wheel_radius>.06</wheel_radius>
    <topic>/{n}/cmd_vel</topic><min_linear_velocity>0</min_linear_velocity>
    <max_linear_velocity>.6</max_linear_velocity><max_angular_velocity>1.5</max_angular_velocity>
    <min_angular_velocity>-1.5</min_angular_velocity>""")
    folder = ROOT/'models'/n
    folder.mkdir(parents=True, exist_ok=True)
    (folder/'model.sdf').write_text('<sdf version="1.10">'+xml+odom(n)+'</model></sdf>')
    (folder/'model.config').write_text(f'<model><name>{n}</name><version>1</version><sdf version="1.10">model.sdf</sdf></model>')


# Reuse a fixed pool so changing presets never restarts the world or robot plugins.
POOL = [(True,.36)]*2 + [(False,.36)]*4 + [(False,.4)] + [(False,.45)]*6


def placements(layout):
    slots = list(POOL)
    positions = [[i*2., -20., -4.] for i in range(len(slots))]
    for obj in layout['objects']:
        index = slots.index((obj['moving'],obj['radius']))
        slots[index] = None
        positions[index] = [*obj['xy'],.25]
    return positions


def generate(name, layout):
    routes = []

    def route(topic, ros, gz, out=False, dest=None):
        routes.append(dict(gz_topic_name=topic, ros_topic_name=dest or topic,
                           ros_type_name=ros, gz_type_name='gz.msgs.'+gz,
                           direction='ROS_TO_GZ' if out else 'GZ_TO_ROS'))

    route('/dashboard/follower','std_msgs/msg/String','StringMsg',True,'/follower/telemetry')
    route('/arena/selection','std_msgs/msg/String','StringMsg')
    route('/dashboard/contact','std_msgs/msg/String','StringMsg',True,'/evaluation/contacts')
    route('/target/input','std_msgs/msg/Int32','Int32',dest='/target/keypress')
    route('/clock','rosgraph_msgs/msg/Clock','Clock')
    route('/follower/scan','sensor_msgs/msg/LaserScan','LaserScan')
    s = """<sdf version="1.10"><world name="arena">
    <physics name="physics" type="ignored"><max_step_size>.005</max_step_size>
    <real_time_factor>1</real_time_factor></physics>
    <scene><ambient>.75 .75 .75 1</ambient><background>.7 .8 .88 1</background><shadows>false</shadows><grid>false</grid></scene>
    <light name="sun" type="directional"><pose>5 5 10 0 0 0</pose><diffuse>.6 .6 .6 1</diffuse>
    <direction>-.2 .1 -1</direction></light>"""
    for file, cls in [('physics','Physics'),('user-commands','UserCommands'),
                      ('scene-broadcaster','SceneBroadcaster'),('contact','Contact'),
                      ('sensors','Sensors')]:
        s += plugin(file,cls,'<render_engine>ogre2</render_engine>' if cls=='Sensors' else '')
    for i,(x,y,z,w,l,h) in enumerate([(5,5,-.05,10,10,.1),(-.05,5,.08,.1,10,.16),
            (10.05,5,.08,.1,10,.16),(5,-.05,.08,10,.1,.16),(5,10.05,.08,10,.1,.16)]):
        s += f'<model name="floor{i}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose><link name="box">'
        s += shape(f'<box><size>{w} {l} {h}</size></box>', '.32 .39 .45' if i else '.78 .83 .87')+'</link></model>'
    for n in ('follower','target'):
        x,y,a = layout[n]
        s += f'<include><uri>model://{n}</uri><pose>{x} {y} .001 0 0 {a}</pose></include>'
        route(f'/{n}/tf','tf2_msgs/msg/TFMessage','Pose_V',dest='/tf')
        route(f'/{n}/contacts','ros_gz_interfaces/msg/Contacts','Contacts')
    moving = []
    layout['positions'] = placements(layout)
    for i,(mobile,r) in enumerate(POOL):
        n = f'disk{i}'
        x,y,z = layout['positions'][i]
        s += f'<model name="{n}"><pose>{x} {y} {z} 0 0 0</pose><link name="disk">'
        if mobile:
            s += '<gravity>false</gravity>'
        s += inertia(20,r,.5)+shape(cylinder(r,.5),'.96 .11 .15' if mobile else '.24 .30 .42',mu=0)+'</link>'
        if mobile:
            moving.append(n)
            s += plugin('velocity-control','VelocityControl',f'<topic>/{n}/cmd_vel</topic>')+odom(n)
        else:
            s += '<static>true</static>'
        s += '</model>'
    for n in ['follower','target',*moving]:
        route(f'/{n}/odom','nav_msgs/msg/Odometry','Odometry')
        route(f'/{n}/cmd_vel','geometry_msgs/msg/Twist','Twist',True)
    (ROOT/'worlds'/f'{name}.sdf').write_text(s+'</world></sdf>')
    (ROOT/'config'/f'{name}.yaml').write_text(yaml.safe_dump(routes))
    (ROOT/'config'/f'{name}.json').write_text(json.dumps(layout))


if __name__ == '__main__':
    for d in ['config','worlds']:
        (ROOT/d).mkdir(exist_ok=True)
    robot('follower',FOLLOWER['shape']['radius'],.14,'0 .74 .96')
    robot('target',TARGET['shape']['radius'],.26,'1 .45 .035')
    for name, key in zip(NAMES, LAYOUTS):
        generate(name,scene(key))

    demo = scene('Moving obstacles')
    demo['scenario'] = 'Mixed arena'
    demo['objects'].extend([disk(3.,6.3),disk(4.6,3.3),disk(8.6,7.4)])
    generate('demo',demo)
