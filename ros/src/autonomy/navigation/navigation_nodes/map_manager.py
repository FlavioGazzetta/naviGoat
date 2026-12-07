"""Switches between maps, and between mapping and localisation, without restarting. Started by
bringup/launch/robot.launch.py.

/navigation/use_map ("lab"): open <maps_dir>/lab.db, or start a new map if it doesn't exist yet.
/navigation/map_mode ("mapping" or "localisation"): change the mode on the current map.
/navigation/maps (out, latched): a JSON list of the maps there are, so the middleman knows which names it can switch to.

    python3 map_manager.py --ros-args -p maps_dir:=/workspace/ros/src/bringup/maps -p map:=lab -p mode:=localisation
"""

# ok so each map is one RTAB-Map database file (lab.db), with its saved places next to it (lab_places.yaml).
# RTAB-Map can open another database while it runs (its load_database service) and switch between mapping and
# localisation (set_mode_mapping / set_mode_localization), so this node just calls those services, then tells
# places_node which places file goes with the new map, and remembers the map for the next start (current_map.txt).

import json  # the current map is sent as a JSON string
import os
import re  # to turn a spoken name into a file name
import shutil  # to copy a map
import signal  # only used at the very end, to stop cleanly
import sqlite3  # a map is an SQLite database

import rclpy
from action_msgs.srv import CancelGoal  # the service every ROS action has to cancel its goals
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rtabmap_msgs.srv import LoadDatabase  # RTAB-Map's "open this database" service
from std_msgs.msg import String
from std_srvs.srv import Empty  # RTAB-Map's set_mode services take an empty request

# robot.launch.py reads this file at start-up to open the same map again
CURRENT_MAP_FILE = 'current_map.txt'


def map_name(text):
    """'  The Lab map ' -> 'lab', 'second floor' -> 'second_floor': a name that can also be a file name."""
    # lowercase, and squash the extra spaces
    name = ' '.join(text.lower().split())
    # people say "the lab map": keep just "lab"
    if name.startswith('the '):
        name = name[4:]
    if name.endswith(' map'):
        name = name[:-4]
    # anything that isn't a letter or a digit (spaces included) becomes _, so it's a safe file name
    name = re.sub(r'[^a-z0-9]+', '_', name)
    return name.strip('_')


def last_map(maps_dir, default='lab'):
    """The map the robot was on last time, from current_map.txt. default if there's no file yet."""
    path = os.path.join(maps_dir, CURRENT_MAP_FILE)
    if not os.path.exists(path):
        return default
    with open(path) as f:
        return map_name(f.read()) or default


def usable(database):
    """Whether RTAB-Map can open this map: not damaged, and with something in it."""
    # opened for writing on purpose: if the robot was switched off in the middle of a write, SQLite undoes that write now
    try:
        connection = sqlite3.connect(f'file:{database}?mode=rw', uri=True)
        try:
            return (connection.execute('PRAGMA quick_check(1)').fetchone()[0] == 'ok'
                    and connection.execute('SELECT COUNT(*) FROM Node').fetchone()[0] > 0)
        finally:
            connection.close()
    except sqlite3.DatabaseError as error:
        return 'locked' in str(error)  # in use by RTAB-Map right now, so it did open


def prepare_map(maps_dir, name):
    """Check a map before RTAB-Map opens it: a damaged one makes RTAB-Map crash. Returns 'ok' (or there is no such map
    yet), 'restored' (it was damaged, and is now the copy from the last time it was fine) or 'lost' (damaged, no copy: the
    map is not there any more). A damaged map is never deleted, only renamed to <name>.db.damaged."""
    database = os.path.join(maps_dir, name + '.db')
    copy = os.path.join(maps_dir, 'backup', name + '.db')
    if not os.path.exists(database):
        return 'ok'
    if usable(database):
        # fine: keep a copy, for the day it isn't. Written under another name first, so a power cut can't spoil it
        if not os.path.exists(copy) or os.path.getmtime(copy) < os.path.getmtime(database):
            os.makedirs(os.path.dirname(copy), exist_ok=True)
            shutil.copy2(database, copy + '.new')
            os.replace(copy + '.new', copy)
        return 'ok'

    number = 1
    while os.path.exists(f'{database}.damaged{number}'):
        number += 1
    os.replace(database, f'{database}.damaged{number}')
    if os.path.exists(database + '-journal'):  # belongs to the damaged file, and would spoil a new one
        os.replace(database + '-journal', f'{database}.damaged{number}-journal')
    if os.path.exists(copy) and usable(copy):
        shutil.copy2(copy, database)
        return 'restored'
    # the places were positions on that map, so they mean nothing on a new one
    places = os.path.join(maps_dir, name + '_places.yaml')
    if os.path.exists(places):
        os.replace(places, f'{places}.damaged{number}')
    return 'lost'


class MapManager(Node):
    def __init__(self):
        super().__init__('map_manager')
        # parameters: where the maps are, and the map and mode RTAB-Map was started with (robot.launch.py sets them)
        self.maps_dir = self.declare_parameter('maps_dir', os.path.expanduser('~/.ros/navigoat_maps')).value
        self.map = map_name(self.declare_parameter('map', 'lab').value)
        self.mode = self.declare_parameter('mode', 'localisation').value

        # a switch takes a few steps and RTAB-Map can take seconds to open a big database. While one is going on we
        # remember what we're switching to here, and refuse a second one
        self.busy = False
        self.next_map = None
        self.next_mode = None
        self.next_is_new = False

        # publishers: the current map for everyone (latched), the places file for places_node (latched), and what
        # Pete says out loud
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.current_map_pub = self.create_publisher(String, '/navigation/current_map', latched)
        self.places_file_pub = self.create_publisher(String, '/navigation/places_file', latched)
        self.maps_pub = self.create_publisher(String, '/navigation/maps', latched)
        self.response_pub = self.create_publisher(String, '/pete/response', 10)

        # subscribers: the two commands
        self.create_subscription(String, '/navigation/use_map', self.on_use_map, 10)
        self.create_subscription(String, '/navigation/map_mode', self.on_map_mode, 10)

        # to cancel Nav2's goals before changing the map under them (see mode_manager.py)
        self.cancel_to_pose = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.cancel_through_poses = self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')

        # RTAB-Map's services. They're looked up when needed (find_service), because RTAB-Map may start after us
        self.rtabmap_clients = {}  # service name -> client

        # something to say once Pete is there to say it, from the launch: that the map was damaged
        self.notice = self.declare_parameter('notice', '').value
        if self.notice:
            self.create_timer(2.0, self.say_notice)

        os.makedirs(self.maps_dir, exist_ok=True)
        self.announce()
        self.get_logger().info(f'Map: {self.map} ({self.mode}) in {self.maps_dir}')

    # --- small helpers ---

    def database(self, name):
        # the RTAB-Map database of a map: lab -> <maps_dir>/lab.db
        return os.path.join(self.maps_dir, name + '.db')

    def say(self, text):
        self.response_pub.publish(String(data=text.replace('_', ' ')))  # "map_1" is said "map 1"

    def say_notice(self):
        if self.notice and self.response_pub.get_subscription_count() > 0:
            self.say(self.notice)
            self.notice = ''

    def announce(self):
        """Tell everyone which map we're on: the current map, places_node's file, and current_map.txt."""
        current = {'map': self.map, 'mode': self.mode, 'database': self.database(self.map)}
        self.current_map_pub.publish(String(data=json.dumps(current)))
        # the places saved on this map are next to it: lab.db -> lab_places.yaml
        places_file = os.path.join(self.maps_dir, self.map + '_places.yaml')
        self.places_file_pub.publish(String(data=places_file))
        # every map there is: the databases whose name use_map could open, and this one (a new map has no file yet)
        maps = {f[:-3] for f in os.listdir(self.maps_dir) if f.endswith('.db') and map_name(f[:-3]) == f[:-3]}
        self.maps_pub.publish(String(data=json.dumps(sorted(maps | {self.map}))))
        with open(os.path.join(self.maps_dir, CURRENT_MAP_FILE), 'w') as f:
            f.write(self.map + '\n')

    def find_service(self, ending, service_type, type_name):
        """A client for the service whose name ends with ending (e.g. 'load_database'), or None if it isn't up."""
        # our SLAM launch starts RTAB-Map without a namespace, other launches give it one (/rtabmap/load_database),
        # so we look through all the services there are for one whose name ends right
        for name, types in self.get_service_names_and_types():
            if not name.endswith('/' + ending) or type_name not in types:
                continue
            if name not in self.rtabmap_clients:
                self.rtabmap_clients[name] = self.create_client(service_type, name)
            if self.rtabmap_clients[name].service_is_ready():
                return self.rtabmap_clients[name]
        return None

    def set_mode_service(self, mode):
        # RTAB-Map spells it the American way
        if mode == 'localisation':
            return self.find_service('set_mode_localization', Empty, 'std_srvs/srv/Empty')
        return self.find_service('set_mode_mapping', Empty, 'std_srvs/srv/Empty')

    def cancel_nav2_goals(self):
        for client in (self.cancel_to_pose, self.cancel_through_poses):
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())

    def failed(self, log_text, spoken):
        self.busy = False
        self.get_logger().error(log_text)
        self.say(spoken)

    # --- switching maps: on_use_map -> RTAB-Map opens the database -> opened -> RTAB-Map sets the mode -> switched ---

    def on_use_map(self, msg):
        name = map_name(msg.data)
        if not name:
            return
        if self.busy:
            self.say('I am still switching maps.')
            return
        # a damaged map would crash RTAB-Map
        if name != self.map and prepare_map(self.maps_dir, name) == 'lost':
            self.get_logger().error(f'{self.database(name)} is damaged, renamed to .damaged')
            self.say(f"The {name} map is damaged, I can't open it.")
            self.announce()
            return
        # a map we already have is opened to localise on it; a new name starts a new map
        is_new = not os.path.exists(self.database(name))
        mode = 'mapping' if is_new else 'localisation'
        if name == self.map and mode == self.mode:
            self.say(f'I am already on the {name} map.')
            return

        load_database = self.find_service('load_database', LoadDatabase, 'rtabmap_msgs/srv/LoadDatabase')
        if load_database is None or self.set_mode_service(mode) is None:
            self.failed('RTAB-Map\'s load_database / set_mode services are not running', "I can't switch maps right now.")
            return

        # never change the map under a goal that's being driven
        self.cancel_nav2_goals()
        self.busy = True
        self.next_map, self.next_mode, self.next_is_new = name, mode, is_new
        self.get_logger().info(f'Opening {self.database(name)} for {mode}')
        request = LoadDatabase.Request()
        request.database_path = self.database(name)  # a new file is created if it doesn't exist
        request.clear = False  # never wipe an existing map
        # "async" means we don't wait here: when RTAB-Map answers, opened() gets called
        future = load_database.call_async(request)
        future.add_done_callback(self.opened)

    def opened(self, future):
        if future.exception() is not None:
            self.failed(f'load_database failed: {future.exception()}', f"I couldn't open the {self.next_map} map.")
            return
        # RTAB-Map keeps its old mode when it opens another database, so set the one this map needs
        set_mode = self.set_mode_service(self.next_mode)
        if set_mode is None:
            self.failed('RTAB-Map\'s set_mode service went away', f"I couldn't set the mode on the {self.next_map} map.")
            return
        future = set_mode.call_async(Empty.Request())
        future.add_done_callback(self.switched)

    def switched(self, future):
        if future.exception() is not None:
            self.failed(f'set_mode failed: {future.exception()}', f"I couldn't set the mode on the {self.next_map} map.")
            return
        self.busy = False
        self.map, self.mode = self.next_map, self.next_mode
        self.announce()
        self.get_logger().info(f'Map: {self.map} ({self.mode})')
        if self.next_is_new:
            self.say(f'Started a new map called {self.map}. Drive me around to map it.')
        else:
            self.say(f'Using the {self.map} map.')

    # --- changing the mode on the current map ---

    def on_map_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode == 'localization':
            mode = 'localisation'  # accept both spellings
        if mode not in ('mapping', 'localisation'):
            self.get_logger().warning(f'Unknown map mode {msg.data!r}, use "mapping" or "localisation"')
            return
        if self.busy or mode == self.mode:
            return
        service = self.set_mode_service(mode)
        if service is None:
            self.failed('RTAB-Map\'s set_mode services are not running', "I can't change the map mode right now.")
            return
        self.busy = True
        self.next_mode = mode
        future = service.call_async(Empty.Request())
        future.add_done_callback(self.mode_changed)

    def mode_changed(self, future):
        if future.exception() is not None:
            self.failed(f'set_mode failed: {future.exception()}', "I couldn't change the map mode.")
            return
        self.busy = False
        self.mode = self.next_mode
        self.announce()
        if self.mode == 'mapping':
            self.say(f'Mapping on the {self.map} map.')
        else:
            self.say(f'Localising on the {self.map} map.')


def main():
    rclpy.init()  # start ROS in this program
    node = MapManager()
    try:
        rclpy.spin(node)  # keeps the node running, and calls our functions when messages and answers come
    except BaseException:  # Ctrl+C, the launch file stopping us, or a real error
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # ros2 launch sends Ctrl+C a second time: ignore it
        if rclpy.ok():  # ROS is still running, so this is a real error: show it
            raise


# this runs main() when the file is started with: python3 map_manager.py
if __name__ == '__main__':
    main()
