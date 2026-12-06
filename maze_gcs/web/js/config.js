// =============================================================================
// config.js – GUI settings
//
// DEFAULTS mirrors config/gcs.yaml. When the page is served by gcs_web_server
// (ros2 launch maze_gcs gcs.launch.py), /config.json holds the YAML file's
// values and they override these. When the page is opened another way (e.g.
// the online preview), /config.json is missing and these defaults are used.
// =============================================================================

export const DEFAULTS = {
  connection: { rosbridge_url: '', rosbridge_port: 9090, latency_target_ms: 500, stale_after_s: 3.0 },
  topics: {
    map:              { name: '/map', type: 'nav_msgs/msg/OccupancyGrid', throttle_ms: 1000 },
    costmap:          { name: '/global_costmap/costmap', type: 'nav_msgs/msg/OccupancyGrid', throttle_ms: 2000 },
    tf:               { name: '/tf', type: 'tf2_msgs/msg/TFMessage', throttle_ms: 0 },
    tf_static:        { name: '/tf_static', type: 'tf2_msgs/msg/TFMessage', throttle_ms: 0 },
    odom:             { name: '/odom', type: 'nav_msgs/msg/Odometry', throttle_ms: 50 },
    scan:             { name: '/scan', type: 'sensor_msgs/msg/LaserScan', throttle_ms: 100 },
    imu:              { name: '/imu', type: 'sensor_msgs/msg/Imu', throttle_ms: 20 },
    joint_states:     { name: '/joint_states', type: 'sensor_msgs/msg/JointState', throttle_ms: 50 },
    cmd_vel:          { name: '/cmd_vel', type: 'geometry_msgs/msg/Twist', throttle_ms: 50 },
    battery:          { name: '/battery_state', type: 'sensor_msgs/msg/BatteryState', throttle_ms: 1000 },
    camera:           { name: '/camera/image_raw/compressed', type: 'sensor_msgs/msg/CompressedImage', throttle_ms: 150 },
    classification:   { name: '/gcs/classification', type: 'std_msgs/msg/String', throttle_ms: 0 },
    explore_status:   { name: '/explore/status', type: 'explore_lite_msgs/msg/ExploreStatus', throttle_ms: 0 },
    explore_exits:    { name: '/explore/exits', type: 'explore_lite_msgs/msg/FrontierArray', throttle_ms: 0 },
    frontiers:        { name: '/explore/frontier_states', type: 'explore_lite_msgs/msg/FrontierArray', throttle_ms: 1000 },
    delivery_objects: { name: '/delivery/objects', type: 'maze_interfaces/msg/DeliveryObjectArray', throttle_ms: 0 },
    delivery_exits:   { name: '/delivery/exits', type: 'maze_interfaces/msg/ExitBinArray', throttle_ms: 0 },
    delivery_plan:    { name: '/delivery/plan', type: 'maze_interfaces/msg/DeliveryPlan', throttle_ms: 0 },
    plan_path:        { name: '/delivery/plan_path', type: 'nav_msgs/msg/Path', throttle_ms: 500 },
    nav_path:         { name: '/plan', type: 'nav_msgs/msg/Path', throttle_ms: 500 },
    mission_status:   { name: '/delivery/mission_status', type: 'std_msgs/msg/String', throttle_ms: 0 },
    collision:        { name: '/safety/collision', type: 'std_msgs/msg/String', throttle_ms: 0 },
    rosout:           { name: '/rosout', type: 'rcl_interfaces/msg/Log', throttle_ms: 0 },
  },
  commands: {
    teleop_cmd_vel: { name: '/gcs/cmd_vel_teleop', type: 'geometry_msgs/msg/Twist' },
    estop:          { name: '/gcs/estop', type: 'std_msgs/msg/Bool' },
    hold:           { name: '/gcs/hold', type: 'std_msgs/msg/Bool' },
    heartbeat:      { name: '/gcs/heartbeat', type: 'std_msgs/msg/Bool' },
    explore_resume: { name: '/explore/resume', type: 'std_msgs/msg/Bool' },
    start_service:  { name: '/mock_task_manager/start', type: 'std_srvs/srv/Trigger' },
    stop_service:   { name: '/task_manager/stop', type: 'std_srvs/srv/Trigger' },
  },
  robot: {
    map_frame: 'map', odom_frame: 'odom', base_frame: 'base_link',
    wheel_radius: 0.040, lx: 0.075, ly: 0.10, footprint: [0.30, 0.25],
    wheel_joints: {
      front_left: 'front_left_wheel_joint', front_right: 'front_right_wheel_joint',
      rear_left: 'rear_left_wheel_joint', rear_right: 'rear_right_wheel_joint',
    },
    max_wheel_speed: 10.0, cruise_speed: 0.30,
  },
  teleop: { max_linear: 0.20, max_angular: 1.0, rate_hz: 10 },
  battery: { cells: 3, full_v: 12.6, nominal_v: 11.1, warn_v: 10.8, critical_v: 10.2, capacity_ah: 5.2 },
  mission: { time_limit_s: 1800, expected_exits: 3, max_collisions: 1 },
  collision: { decel_threshold: 4.0, min_cmd_speed: 0.05 },
};

// Topics whose silence is a problem worth reporting as a fault (the rest are
// "nice to have" and only show "no data" on their own tab).
export const ESSENTIAL_TOPICS = ['map', 'scan', 'imu', 'odom', 'tf'];

// Topics published only when something changes (latched or event-like). They
// are never "stale": a quiet /delivery/plan just means nothing changed.
export const EVENT_TOPICS = ['tf_static', 'classification', 'explore_status', 'explore_exits',
  'delivery_objects', 'delivery_exits', 'delivery_plan', 'plan_path', 'nav_path', 'mission_status',
  'collision', 'rosout', 'map', 'costmap', 'frontiers'];

// Plain-language names, used in Simple mode instead of topic names.
export const FRIENDLY = {
  map: 'Maze map (SLAM)', costmap: 'Cost map', tf: 'Robot position (TF)', tf_static: 'Static frames',
  odom: 'Wheel odometry', scan: 'LiDAR', imu: 'IMU', joint_states: 'Wheel encoders',
  cmd_vel: 'Drive commands', battery: 'Battery', camera: 'Camera',
  classification: 'Object classifier', explore_status: 'Exploration status',
  explore_exits: 'Exits found', frontiers: 'Frontiers', delivery_objects: 'Objects',
  delivery_exits: 'Exit bins', delivery_plan: 'Delivery plan', plan_path: 'Planned route',
  nav_path: 'Current route (Nav2)', mission_status: 'Task manager', collision: 'Collision alerts',
  rosout: 'ROS log',
};

/** Deep-merge b into a (b wins). Arrays are replaced, not merged. */
function merge(a, b) {
  if (b === null || typeof b !== 'object' || Array.isArray(b)) return b === undefined ? a : b;
  const out = { ...a };
  for (const k of Object.keys(b)) out[k] = (a && k in a) ? merge(a[k], b[k]) : b[k];
  return out;
}

/** Load /config.json if the ROS web server provides it, else use DEFAULTS. */
export async function loadConfig() {
  try {
    const r = await fetch('config.json', { cache: 'no-store' });
    if (r.ok) {
      const json = await r.json();
      return merge(DEFAULTS, json);
    }
  } catch (_) { /* not served by gcs_web_server: fine */ }
  return structuredClone(DEFAULTS);
}
