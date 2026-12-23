"""Route Gazebo Harmonic Contact system's scoped output to the existing ROS names."""
import yaml
import generate

def scoped(owner):
    return f'/world/arena/model/{owner}/link/base_link/sensor/bumper/contact'

def install():
    original=generate.generate
    def create(name,layout):
        original(name,layout)
        file=generate.ROOT/'config'/f'{name}.yaml'
        routes=yaml.safe_load(file.read_text())
        for route in routes:
            if route['gz_type_name']=='gz.msgs.Contacts':
                owner=route['ros_topic_name'].split('/')[1]
                route['gz_topic_name']=scoped(owner)
        file.write_text(yaml.safe_dump(routes))
    generate.generate=create
