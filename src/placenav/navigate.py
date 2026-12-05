import numpy as np
import torch
import yaml
import copy
import argparse
import json
import math
import time
from collections import OrderedDict

from pathlib import Path
from typing import List, Tuple, Dict
from threading import Condition, Lock

# ROS
import rospy
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32MultiArray, Time

# Place recognition
from place_recognition.bayesian_querier import PlaceRecognitionTopologicalFilter
from place_recognition.sliding_window_querier import PlaceRecognitionSlidingWindowFilter
from place_recognition.feature_extractor import FeatureExtractor
from place_recognition import extract_database
from place_recognition.vpr_config import image_transform, database_signature
from place_recognition.odometry_motion import OdometryHistory
from placenav.topomap_odometry import OdomSample
from placenav.subgoal_selector import ProgressSubgoalSelector
from placenav.goal_evaluation import GoalEvaluationConfig, evaluate_goal

import parser
from utils import (to_numpy, load_model, read_image, get_image_transform,
                   waypoints_to_ros_msg, bridge, odometry_msg_to_numpy)
from frame_gate import FrameGate

# Visualization
from placenav_viz_msgs.msg import Viz, LocalizationDiagnostics, GoalEvaluation

SUBGOAL_COMMAND_TOPIC = '/toponav/subgoal_command'  # --nav-role localization -> waypoint
HEADING_ALIGN_TOPIC = '/toponav/heading_align'  # --heading-align -> gnm_path_adapter

class PlaceNavNode:

    img_suffix = ['png', 'jpg', 'jpeg']

    def __init__(
            self,
            args: argparse.Namespace,
        ):
        self.motion_model = args.motion_model
        # full: one process. localization / waypoint: the two halves on two machines.
        self.nav_role = getattr(args, 'nav_role', 'full')
        self.local_pose_enabled = args.local_pose and self.nav_role != 'waypoint'
        self.wp_goal_pose = getattr(args, 'wp_goal_pose', False)
        self._wp_goal_mode = None
        if self.motion_model == 'odometry' and not (
                args.topomap_base_dir / args.topomap_dir / 'node_odometry.json').is_file():
            raise FileNotFoundError('Odometry motion requires node_odometry.json; '
                                    'use an odometry map or --motion-model legacy')
        self._odom_child_frame = None
        if self.motion_model == 'odometry':
            # Same body frame check as the VPR motion model, also without VPR (--nav-role waypoint).
            odometry_path = args.topomap_base_dir / args.topomap_dir / 'node_odometry.json'
            self._odom_child_frame = json.loads(
                odometry_path.read_text(encoding='utf-8')).get('child_frame_id')
        self.odom_max_gap = args.odom_max_gap
        self.goal_evaluation_config = GoalEvaluationConfig(
            args.goal_eval_position_tolerance, args.goal_eval_yaw_tolerance,
            args.goal_eval_neighborhood_radius)
        # Set device to cuda if requested and available
        if args.device == "cuda" and torch.cuda.is_available():
            rospy.loginfo("Using CUDA")
            self.device = torch.device("cuda")
        else:
            rospy.loginfo("Using CPU")
            self.device = torch.device("cpu")

        # Get the image preprocessing transform for the neural network models
        with args.model_config_path.open(encoding="utf-8") as f:
            wp_config = yaml.safe_load(f)[args.wp_model]
        args.img_size = args.img_size or wp_config["image_size"]
        if list(args.img_size) != list(wp_config["image_size"]) and args.wp_model != "gnm_large":
            raise ValueError(f"{args.wp_model} requires image_size={wp_config['image_size']}")
        if not 0 <= args.target_waypoint_idx < wp_config["len_traj_pred"]:
            raise ValueError("--target-waypoint-idx is outside the model's predicted trajectory")
        self._nomad_seed = args.nomad_seed
        self._image_transform = get_image_transform(args.img_size)
        if args.wp_model in ("vint", "nomad", "omnivla_edge"):
            from placenav.waypoint_backends import waypoint_transform
            self._image_transform = waypoint_transform(args.img_size)
        self._vpr_transform = self._image_transform
        # Waypoint model only: VPR keeps the plain images (and its own transform when a VPR model is set up).
        from placenav.waypoint_backends import with_gamma
        self._image_transform = with_gamma(self._image_transform, args.wp_gamma)

        # Load the topological map. --nav-role localization never runs the waypoint model, so
        # it needs only the file names (VPR uses its feature DB, heading alignment reads files).
        from placenav.topomap_cache import waypoint_cache_settings
        self._load_topomap(args.topomap_base_dir, args.topomap_dir,
                           load_images=self.nav_role != 'localization',
                           cache_settings=waypoint_cache_settings(args.wp_model, args.img_size, args.wp_gamma),
                           use_cache=getattr(args, 'topomap_cache', True))

        # Load robot config
        with args.robot_config_path.open(mode="r", encoding="utf-8") as f:
            robot_configs = yaml.safe_load(f)
        self.robot_config = robot_configs[args.robot]
        self.odometry_topic = args.odom_topic or self.robot_config['odom_topic']

        # Initialize place recognition
        if args.subgoal_mode == 'place_recognition' and self.nav_role != 'waypoint':
            self._setup_place_recognition(
                args.model_config_path,
                args.model_weight_dir,
                args.pr_model,
                filter_mode=args.filter_mode,
                transition_model_window_lower=args.transition_model_window_lower,
                transition_model_window_upper=args.transition_model_window_upper,
                bayesian_filter_delta=args.filter_delta,
                recompute_db=args.recompute_place_recognition_db,
                motion_model=self.motion_model,
                odom_noise=args.odom_noise,
                )
            
        # Initialize the waypoint (and temporal distance) model
        self._setup_waypoint_model(
            args.model_config_path,
            args.model_weight_dir,
            args.wp_model,
            args.img_size,
            load=self.nav_role != 'localization',
            )

        self.heading_corrector = None
        self._raw_frames = OrderedDict()
        if getattr(args, 'heading_correction', 'none') != 'none' and self.nav_role != 'waypoint':
            self._setup_heading_correction(args)
        # Like the subgoal selector, heading alignment belongs to the localization side.
        self.heading_aligner = None
        self.heading_align_estimator = None
        self._heading_align_status = None
        if getattr(args, 'heading_align', False) and self.nav_role != 'waypoint':
            self._setup_heading_align(args)

        self._setup_ros()

        if hasattr(self, '_place_recognition_ready_path'):
            ready_tmp_path = self._place_recognition_ready_path.with_suffix(
                self._place_recognition_ready_path.suffix + ".tmp"
            )
            ready_tmp_path.write_text(
                f"images={self.map_size}\n",
                encoding="utf-8",
            )
            ready_tmp_path.replace(self._place_recognition_ready_path)

    def _load_topomap(self, topomap_images_base_dir, topomap_dir: Path, load_images=True,
                      cache_settings=None, use_cache=True):
        # List the topomap images with suffix img_suffix in the directory,
        # extract the filenames and sort them
        from placenav.topomap_cache import load_waypoint_images, topomap_filenames as list_names
        self.topomap_img_dir = topomap_images_base_dir / topomap_dir
        topomap_filenames = list_names(self.topomap_img_dir, self.img_suffix)
        self.map_size = len(topomap_filenames)
        self.topomap_filenames = topomap_filenames
        if not load_images:
            self.topomap_images = None
            rospy.loginfo('Topomap: %d nodes (images not preprocessed: no waypoint model here)',
                          self.map_size)
            return
        # Waypoint-model inputs ([1, C, H, W]); cached on disk because preprocessing every
        # full-resolution node image took minutes on long routes (placenav/topomap_cache.py).
        start = time.time()
        self.topomap_images = load_waypoint_images(
            self.topomap_img_dir, topomap_filenames, self._image_transform,
            cache_settings, use_cache=use_cache and cache_settings is not None, log=rospy.loginfo)
        rospy.loginfo('Topomap: %d node images ready in %.1f s', self.map_size, time.time() - start)

    def _setup_place_recognition(
            self,
            model_config_path: Path,
            model_weight_dir: Path,
            place_recognition_model: str,
            filter_mode: str,
            transition_model_window_lower: int,
            transition_model_window_upper: int,
            bayesian_filter_delta: int,
            recompute_db: bool = False,
            motion_model: str = 'odometry',
            odom_noise: float = 0.1,
        ):
        # Load the place recognition model config
        with model_config_path.open(mode="r", encoding="utf-8") as f:
            confs = yaml.safe_load(f)
            conf = confs[place_recognition_model]
        conf['model']["checkpoint_path"] = model_weight_dir / conf['model']["checkpoint_path"]
        # CosPlace must not change resolution when the waypoint backend changes.
        conf.setdefault('preprocessing', {'resize': [85, 64], 'normalize_first': False})
        self._vpr_transform = image_transform(
            conf['preprocessing']['resize'], conf['preprocessing'].get('normalize_first', False))
        if not conf['model']['checkpoint_path'].is_file():
            raise FileNotFoundError(
                f"Missing {conf['model']['checkpoint_path']}. Prepare the selected VPR model first.")
        signature = database_signature(conf, self.topomap_img_dir, self.topomap_filenames)

        # Extract the global descriptors from the topomap images
        place_recognition_db_path = self.topomap_img_dir / f"global-feats-{place_recognition_model}.h5"
        self._place_recognition_ready_path = Path(f"{place_recognition_db_path}.ready")
        self._place_recognition_ready_path.unlink(missing_ok=True)

        if recompute_db or not extract_database.database_matches_images(
            place_recognition_db_path,
            self.topomap_filenames,
            signature,
        ):
            rospy.loginfo(
                "Place recognition database is missing or incomplete; "
                f"extracting features for {self.map_size} topomap images"
            )
            extract_database.main(
                conf,
                self.topomap_img_dir,
                self._vpr_transform,
                self.topomap_img_dir,
                as_half=False,
                signature=signature,
                image_list=self.topomap_filenames,
                )

        if not extract_database.database_matches_images(
            place_recognition_db_path,
            self.topomap_filenames,
            signature,
        ):
            raise RuntimeError(
                "Place recognition database is incomplete after feature extraction: "
                f"expected {self.map_size} image entries in {place_recognition_db_path}"
            )

        extractor = FeatureExtractor(conf, self.device)

        if filter_mode == 'bayesian':
            self.place_recognition_querier = PlaceRecognitionTopologicalFilter(
                extractor,
                place_recognition_db_path,
                self.topomap_img_dir,
                delta=bayesian_filter_delta,
                window_lower=transition_model_window_lower,
                window_upper=transition_model_window_upper,
                motion_model=motion_model,
                odom_noise=odom_noise,
                )
            
        elif filter_mode == 'sliding_window':
            self.place_recognition_querier = PlaceRecognitionSlidingWindowFilter(
                extractor,
                place_recognition_db_path,
                str(self.topomap_img_dir))
        else:
            raise ValueError(f"Filter mode {filter_mode} not recognized")
        
    def _setup_waypoint_model(
            self,
            model_config_path: Path,
            model_weight_dir: Path,
            model: str,
            img_size: Tuple[int, int],
            load: bool = True,
            ):
        """Load the waypoint model; with load=False (--nav-role localization) only its context size."""
        # Load waypoint model config
        with model_config_path.open(mode="r", encoding="utf-8") as f:
            model_configs = yaml.safe_load(f)
        model_config = model_configs[model]
        model_config["img_size"] = img_size
        model_config["seed"] = self._nomad_seed
        metric_scale = model_config.get("metric_scale")
        if metric_scale == "robot_step":
            self.waypoint_scale = self.robot_config["max_v"] / self.robot_config["frame_rate"]
        elif isinstance(metric_scale, (int, float)):
            self.waypoint_scale = float(metric_scale)  # fixed metres per output unit
        else:
            self.waypoint_scale = 1.0
        rospy.loginfo("Waypoint backend=%s, image=%s, points=%d, XY scale=%g",
                      model, img_size, model_config["len_traj_pred"], self.waypoint_scale)

        # Initialize the context queue
        self.context_size = model_config["context_size"]
        self.context_queue: List[Dict[Time, torch.Tensor]] = []
        if not load:
            self.waypoint_model = None
            rospy.loginfo("Waypoint model not loaded: waypoints come from --nav-role waypoint")
            return

        model_path = model_weight_dir / model_config["checkpoint_path"]
        if not model_path.exists():
            raise FileNotFoundError(f"Model weights not found at {model_path}")
        rospy.loginfo(f"Loading model weights from {model_path}")

        waypoint_model = load_model(
            model_path,
            model_config,
            self.device)
        waypoint_model.eval()
        self.waypoint_model = waypoint_model

    def _setup_heading_correction(self, args):
        """Measure the heading at subgoal switches with the selected estimator (off-thread)."""
        from placenav.heading_correction import AsyncHeadingCorrector, make_heading_estimator
        hfov = args.camera_hfov_deg or self.robot_config.get('camera_hfov_deg')
        if hfov is None:
            raise ValueError('--heading-correction needs --camera-hfov-deg or camera_hfov_deg in the robot config')
        estimator = make_heading_estimator(args.heading_correction, self.topomap_img_dir,
                                           self.topomap_filenames, camera_hfov_deg=float(hfov))
        report = lambda request, error: rospy.logwarn('Heading estimate for node %s failed: %s',
                                                      request.node_idx, error)
        self.heading_corrector = AsyncHeadingCorrector(estimator, on_error=report)
        rospy.loginfo('Heading correction at subgoal switches: %s (camera HFOV %.1f deg)',
                      args.heading_correction, float(hfov))

    def _setup_heading_align(self, args):
        """Image heading alignment at subgoal arrivals (placenav/heading_align.py)."""
        from placenav.heading_correction import make_heading_estimator
        hfov = args.camera_hfov_deg or self.robot_config.get('camera_hfov_deg')
        if hfov is None:
            raise ValueError('--heading-align needs --camera-hfov-deg or camera_hfov_deg in the robot config')
        weights = args.heading_align_weights_dir  # None: PlaceNav's torch hub dir (model_weights/torch_hub_checkpoints)
        self.heading_align_estimator = make_heading_estimator(
            'lg_rotation', self.topomap_img_dir, self.topomap_filenames, camera_hfov_deg=float(hfov),
            resize=args.heading_align_resize, max_keypoints=args.heading_align_max_keypoints,
            min_inliers=args.heading_align_min_inliers, weights_dir=weights)
        rospy.loginfo('Heading alignment at arrivals: start %.0f / done %.0f deg, SuperPoint+LightGlue '
                      'resize %d, %d keypoints, HFOV %.1f deg (%s)', args.heading_align_start_deg,
                      args.heading_align_done_deg, args.heading_align_resize,
                      args.heading_align_max_keypoints, float(hfov), self.heading_align_estimator.device)

    def _remaining_to(self, node):
        """Route metres from the belief's median progress to `node` (None before the first subgoal)."""
        if node is None:
            return None
        motion = self.place_recognition_querier.motion
        if motion.probability is None:
            return None
        cdf = np.cumsum(motion.probability)
        if cdf[-1] <= 0:
            return None
        median = float(motion.grid_s[min(int(np.searchsorted(cdf, 0.5 * cdf[-1])), len(cdf) - 1)])
        return float(motion.node_s[node]) - median

    def _measure_heading(self, image, node):
        """dpsi of the current image against a node image, or None."""
        if image is None:
            rospy.logwarn_throttle(5, 'No retained image for heading alignment')
            return None
        start = time.time()
        try:
            estimate = self.heading_align_estimator.estimate(image, node)
        except Exception as error:  # a broken image must not stop navigation
            rospy.logwarn_throttle(2, 'Heading alignment estimate for node %s failed: %s', node, error)
            return None
        last = self.heading_align_estimator.last
        rospy.logdebug('Heading vs node %s: %s (%d matches, %d inliers, %.0f ms)', node,
                       'none' if estimate is None else '%+.1f deg' % math.degrees(estimate.dpsi),
                       last.get('matches', 0), last.get('inliers', 0), 1000 * (time.time() - start))
        return estimate

    def _publish_heading_align(self, stamp, odometry, command, current_node, subgoal):
        from geometry_msgs.msg import Pose2D
        from placenav_viz_msgs.msg import HeadingAlign
        x, y, yaw = odometry.pose
        message = HeadingAlign()
        message.header.stamp = stamp
        message.header.frame_id = odometry.frame_id
        message.active = command.active
        message.status = command.status
        message.current_node_idx, message.subgoal_idx = current_node, subgoal
        message.node_idx = command.node
        message.dpsi, message.support, message.source = command.dpsi, command.support, command.source
        message.robot = Pose2D(x=x, y=y, theta=yaw)
        message.target_yaw = command.target_yaw if command.active else yaw
        self.heading_align_pub.publish(message)
        if command.status != self._heading_align_status:
            quiet = (None, 'IDLE', 'ALIGNED', 'APPROACH')  # routine; every event is in the bag
            if command.status not in quiet or self._heading_align_status not in quiet:
                rospy.loginfo('Heading align %s at node %s (dpsi %s, %s)', command.status, command.node,
                              'n/a' if math.isnan(command.dpsi) else '%+.0f deg' % math.degrees(command.dpsi),
                              command.source or '-')
            self._heading_align_status = command.status

    def _request_heading(self, stamp):
        """Ask for the heading at the node the tracker was just anchored to."""
        corrector, tracker = getattr(self, 'heading_corrector', None), self.local_pose_tracker
        if corrector is None or tracker is None or tracker.mean is None:
            return
        with self.obs_lock:
            image = self._raw_frames.get(stamp.to_nsec())
        if image is None:
            rospy.logwarn_throttle(5, 'No retained image for a heading measurement')
            return
        from placenav.heading_correction import HeadingRequest
        corrector.submit(HeadingRequest(node_idx=int(tracker.anchor_node), stamp_ns=tracker.last_odometry.stamp_ns,
                                        epoch=tracker.epoch, image=image,
                                        tracker_pose=tuple(float(v) for v in tracker.mean)))

    def _apply_heading_measurements(self):
        corrector, tracker = getattr(self, 'heading_corrector', None), self.local_pose_tracker
        if corrector is None or tracker is None:
            return
        for measurement in corrector.poll():
            request, estimate = measurement.request, measurement.estimate
            delta = tracker.apply_heading(request.node_idx, request.stamp_ns, request.epoch,
                                          request.tracker_pose, estimate.dpsi, estimate.std)
            if delta is None:
                rospy.logwarn('Heading measurement for node %s not applied (tracker reset or invalid)',
                              request.node_idx)
                continue
            late = (tracker.last_odometry.stamp_ns - request.stamp_ns) / 1e9
            rospy.loginfo('Heading at node %s: dpsi %+.1f deg (%s, support %d); heading changed %+.1f deg, %.2f s late',
                          request.node_idx, math.degrees(estimate.dpsi), measurement.method,
                          estimate.support, math.degrees(delta), late)

    def _setup_ros(self):
        self.obs_lock = Lock()
        self.odom_lock = Lock()
        self.odom_condition = Condition(self.odom_lock)
        self.goal_selector = None
        self.local_pose_tracker = None
        self._goal_reached = False
        self._terminal_stop_sent = False
        # max_v is a command limit; a manually recorded bag may move faster.
        self.odom_history = OdometryHistory(
            self.odom_max_gap, max_speed=max(3., 3 * self.robot_config['max_v']))
        self._last_localization_stamp = None
        self._last_odom_epoch = None
        self.subgoal_command = None
        # The waypoint node needs odometry only to move the commanded goal pose to its frames.
        if self.motion_model == 'odometry' and (self.nav_role != 'waypoint' or self.wp_goal_pose):
            self.odom_sub = rospy.Subscriber(
                self.odometry_topic, Odometry, self.odom_callback, queue_size=100)
        # Inference starts when a frame arrives (no 0-200 ms wait for a free-running timer).
        self.frame_gate = FrameGate(self.robot_config['frame_rate'], is_shutdown=rospy.is_shutdown)

        obs_sub = rospy.Subscriber(
            self.robot_config['camera_topic'],
            Image,
            self.obs_callback,
            queue_size=1)
        
        self.waypoint_pub = rospy.Publisher(
            self.robot_config['waypoint_topic'],
            Float32MultiArray,
            queue_size=1)
        
        self.stop_sub = rospy.Subscriber(
            self.robot_config['stop_topic'],
            Bool,
            self.stop_callback,
            queue_size=1)
        
        self.goal_pub = rospy.Publisher(
            self.robot_config['reached_goal_topic'],
            Bool,
            queue_size=1, latch=True)
        self.stop_pub = rospy.Publisher(
            self.robot_config['stop_topic'], Bool, queue_size=1, latch=True)
        
        self.viz_pub = rospy.Publisher(
            self.robot_config['toponav_viz_info_topic'],
            Viz,
            queue_size=1)
        # # publish subgoal images
        # self.subgoal_pub = rospy.Publisher(
        #     "/toponav/subgoal_image",
        #     Image,
        #     queue_size=1,
        #     latch=True
        # )
        # self._last_subgoal_idx = None

        self.localization_diagnostics_pub = rospy.Publisher(
            self.robot_config['localization_diagnostics_topic'],
            LocalizationDiagnostics,
            queue_size=1)
        self.goal_evaluation_pub = rospy.Publisher(
            '/toponav/goal_evaluation', GoalEvaluation, queue_size=1)
        if self.local_pose_enabled:
            from placenav_viz_msgs.msg import LocalGoalPose
            self.local_pose_pub = rospy.Publisher('/toponav/local_goal_pose', LocalGoalPose, queue_size=1)
        if getattr(self, 'heading_align_estimator', None) is not None:
            from placenav_viz_msgs.msg import HeadingAlign
            self.heading_align_pub = rospy.Publisher(HEADING_ALIGN_TOPIC, HeadingAlign, queue_size=1)
        if self.nav_role == 'localization':
            from placenav_viz_msgs.msg import SubgoalCommand
            # Latched: a restarted waypoint node gets the last command (and a final reached_goal).
            self.subgoal_command_pub = rospy.Publisher(
                SUBGOAL_COMMAND_TOPIC, SubgoalCommand, queue_size=1, latch=True)
        elif self.nav_role == 'waypoint':
            from placenav_viz_msgs.msg import SubgoalCommand
            self.subgoal_command_sub = rospy.Subscriber(
                SUBGOAL_COMMAND_TOPIC, SubgoalCommand, self.subgoal_command_callback, queue_size=1)

        # Both halves of a split run on one ROS master; the GUI waits for /PlaceNavNode.
        rospy.init_node("PlaceNavWaypointNode" if self.nav_role == 'waypoint' else "PlaceNavNode",
                        anonymous=False)
        rospy.on_shutdown(self.publish_terminal_stop)
        rospy.loginfo('Localization motion model=%s, odometry=%s',
                      self.motion_model, self.odometry_topic)

        
    def obs_callback(self, msg: Image):
        if self._terminal_stop_sent:
            return
        img = bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        vpr_img = self._vpr_transform(img).unsqueeze(0)
        with self.obs_lock:
            if (getattr(self, 'heading_corrector', None) is not None or
                    getattr(self, 'heading_align_estimator', None) is not None):
                # Full image for heading measurements; kept apart from the copied context.
                self._raw_frames[msg.header.stamp.to_nsec()] = img
                while len(self._raw_frames) > self.context_size + 2:
                    self._raw_frames.popitem(last=False)
            if (self.motion_model == 'odometry' and self.context_queue and
                    msg.header.stamp < self.context_queue[-1]['timestamp']):
                self.context_queue.clear()
            img = self._image_transform(img).unsqueeze(0)
            if len(self.context_queue) < self.context_size + 1:
                self.context_queue.append( {'timestamp': msg.header.stamp, 'img': img, 'vpr_img': vpr_img})
            else:            
                self.context_queue.pop(0)
                self.context_queue.append({'timestamp': msg.header.stamp, 'img': img, 'vpr_img': vpr_img})
        self.frame_gate.notify()

    def odom_callback(self, msg: Odometry):
        if self._terminal_stop_sent:
            return
        q = msg.pose.pose.orientation
        expected = self._odom_child_frame
        if (msg.child_frame_id != expected or
                not np.isfinite([q.x, q.y, q.z, q.w]).all() or
                q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1e-12):
            rospy.logwarn_throttle(5, 'Ignoring invalid odometry or unexpected body frame')
            return
        pose = tuple(float(v) for v in odometry_msg_to_numpy(msg))
        sample = OdomSample(msg.header.stamp.to_nsec(), pose,
                            msg.header.frame_id, msg.child_frame_id)
        try:
            with self.odom_condition:
                reason = self.odom_history.add(sample)
                self.odom_condition.notify_all()
            if reason:
                rospy.logwarn('Odometry continuity reset: %s', reason)
        except ValueError as error:
            rospy.logwarn_throttle(5, str(error))

    def _image_odometry(self, stamp_ns):
        with self.odom_condition:
            epoch = self.odom_history.epoch
            # Keep this image/context while waiting for its future odometry sample.
            while not (rospy.is_shutdown() or self._terminal_stop_sent):
                if self.odom_history.epoch != epoch:
                    return None
                with self.obs_lock:
                    if (self.context_queue and
                            self.context_queue[-1]['timestamp'].to_nsec() < stamp_ns):
                        return None
                sample = self.odom_history.at(stamp_ns)
                if sample is not None:
                    break
                # Once odometry has passed this stamp, a missing bracket/gap
                # cannot be repaired by waiting for more future samples.
                if (self.odom_history.samples and
                        self.odom_history.samples[-1].stamp_ns >= stamp_ns):
                    return None
                rospy.logwarn_throttle(5, 'Waiting for image-time odometry on %s',
                                       self.odometry_topic)
                self.odom_condition.wait(timeout=.1)  # Wall time; check stop even without sensors.
            else:
                return None
        if sample is not None and epoch != self._last_odom_epoch:
            querier = getattr(self, 'place_recognition_querier', None)
            if querier is not None:
                querier.reset_odometry()
            if self.local_pose_tracker is not None and self.local_pose_tracker.mean is not None:
                self.local_pose_tracker.invalidate('ODOMETRY_DISCONTINUITY')
            if self.goal_selector is not None:
                self.goal_selector.clear_odometry_reference()
            self._last_odom_epoch = epoch
        return sample

    def _waypoint_goal_pose(self, subgoal_idx, odometry):
        """Relative subgoal pose for OmniVLA-edge (--wp-goal-pose), or None for the image-only goal.

        Uses the same LocalPoseTracker estimate as /toponav/local_goal_pose, only while it
        is initialised, odometry-continuous and updated at this image's odometry stamp.
        """
        tracker = getattr(self, 'local_pose_tracker', None)
        usable = (tracker is not None and tracker.mean is not None and tracker.continuous and
                  odometry is not None and tracker.last_odometry is not None and
                  tracker.last_odometry.stamp_ns == odometry.stamp_ns)
        mode = 'subgoal image and local pose' if usable else 'subgoal image only'
        previous = getattr(self, '_wp_goal_mode', None)
        if mode != previous:
            log = rospy.loginfo if usable or previous is None else rospy.logwarn
            log('OmniVLA-edge goal: %s', mode)
            self._wp_goal_mode = mode
        return tracker.goal(subgoal_idx)[0] if usable else None

    def stop_callback(self, msg: Bool):
        if msg.data and not self._terminal_stop_sent:
            rospy.loginfo("Stopping...")
            rospy.signal_shutdown("shutdown")

    def publish_terminal_stop(self):
        """Send a terminal event before transports close; use wall time if paused."""
        if self._terminal_stop_sent:
            return
        self._terminal_stop_sent = True
        if getattr(self, 'nav_role', 'full') == 'waypoint':
            # Goal and stop events belong to the localization node; a restarted waypoint
            # node must not end the session there.
            for _ in range(3):
                self.waypoint_pub.publish(Float32MultiArray(data=[0., 0.]))
                time.sleep(.05)
            return
        publisher = self.goal_pub if self._goal_reached else self.stop_pub
        for _ in range(3):
            self.waypoint_pub.publish(Float32MultiArray(data=[0., 0.]))
            publisher.publish(Bool(data=True))
            time.sleep(.05)

    def _publish_subgoal_command(self, stamp, current_node_idx, subgoal_idx, reached_goal, goal_pose):
        from placenav_viz_msgs.msg import SubgoalCommand
        message = SubgoalCommand()
        message.header.stamp = stamp
        message.header.frame_id = self._odom_child_frame or ''
        message.current_node_idx, message.subgoal_idx = int(current_node_idx), int(subgoal_idx)
        message.reached_goal = bool(reached_goal)
        if goal_pose is not None:
            message.goal_pose_valid = True
            message.goal_x, message.goal_y, message.goal_yaw = (float(v) for v in goal_pose)
        self.subgoal_command_pub.publish(message)

    def subgoal_command_callback(self, message):
        from placenav.split_navigation import SubgoalCommand, valid_goal_pose
        pose = (valid_goal_pose((message.goal_x, message.goal_y, message.goal_yaw))
                if message.goal_pose_valid else None)
        command = SubgoalCommand(message.header.stamp.to_nsec(), int(message.current_node_idx),
                                 int(message.subgoal_idx), bool(message.reached_goal), pose)
        with self.obs_lock:
            self.subgoal_command = command
        if command.reached_goal:
            self.frame_gate.notify()  # stop now, even without a new camera frame

    def _moved_goal_pose(self, command, stamp_ns):
        """The command's relative goal at this frame (odometry between the two image times),
        or None for the image-only goal."""
        from placenav.split_navigation import move_goal_pose
        reason, now, then = None, None, None
        if command.goal_pose is None:
            reason = 'no valid local pose from localization'
        else:
            now = self._image_odometry(stamp_ns)
            with self.odom_condition:
                then = self.odom_history.at(command.stamp_ns)
                same_epoch = self.odom_history.epoch == self._last_odom_epoch
            if now is None or then is None or not same_epoch:
                reason = 'no continuous odometry between the command and this frame'
        mode = 'subgoal image only (%s)' % reason if reason else 'subgoal image and local pose'
        if mode != self._wp_goal_mode:
            log = rospy.loginfo if reason is None or self._wp_goal_mode is None else rospy.logwarn
            log('OmniVLA-edge goal: %s', mode)
            self._wp_goal_mode = mode
        return None if reason else move_goal_pose(command.goal_pose, then.pose, now.pose)

    def navigate_waypoints(self, args: argparse.Namespace):
        """--nav-role waypoint: waypoints toward the subgoal of the latest localization command.

        Runs on every new camera frame in parallel with the localization node; it never waits
        for the command of its own frame.
        """
        from placenav.split_navigation import command_status
        rospy.loginfo('Waypoint inference only: subgoals from %s (timeout %.2f s)',
                      SUBGOAL_COMMAND_TOPIC, args.subgoal_command_timeout)
        max_age_ns = int(args.subgoal_command_timeout * 1e9)
        avg_runtime, avg_runtime_count = 0., 0
        last_stamp_ns = None
        rate = self.frame_gate
        while not rospy.is_shutdown():
            rate.sleep()  # next camera frame (or a final command)
            with self.obs_lock:
                command = self.subgoal_command
                # Entries are replaced, never modified: a shallow copy is a consistent snapshot.
                context = list(self.context_queue)
            if command is not None and command.reached_goal:
                self._goal_reached = True
                self.publish_terminal_stop()
                rospy.loginfo('Localization reached the goal. Stopping...')
                return
            if len(context) < self.context_size + 1:
                continue
            start_time = time.time()
            stamp = context[-1]['timestamp']
            stamp_ns = stamp.to_nsec()
            if stamp_ns == last_stamp_ns:
                continue
            last_stamp_ns = stamp_ns
            previous_ns = context[-2]['timestamp'].to_nsec() if len(context) > 1 else None
            problem = command_status(command, stamp_ns, previous_ns, self.map_size, max_age_ns)
            if problem:
                rospy.logwarn_throttle(2.0, 'No waypoints: %s', problem)
                continue
            goal_pose = self._moved_goal_pose(command, stamp_ns) if self.wp_goal_pose else None
            context_tensor = torch.cat([obs['img'] for obs in context], dim=1).to(self.device)
            sg_img = self.topomap_images[command.subgoal_idx].to(self.device)
            with torch.no_grad():
                if goal_pose is None:
                    _, waypoints = self.waypoint_model(context_tensor, sg_img)
                else:
                    _, waypoints = self.waypoint_model(context_tensor, sg_img, goal_pose=goal_pose)
            waypoints = to_numpy(waypoints[0])
            if not np.isfinite(waypoints).all():
                rospy.logerr_throttle(2.0, "Non-finite waypoint prediction; not publishing path")
                continue
            waypoints[:, :2] *= self.waypoint_scale
            self.waypoint_pub.publish(Float32MultiArray(data=waypoints[args.target_waypoint_idx]))
            viz_msg = Viz()
            viz_msg.query_timestamp = stamp
            viz_msg.subgoal_idx = command.subgoal_idx
            viz_msg.waypoints = waypoints_to_ros_msg(waypoints)
            self.viz_pub.publish(viz_msg)
            loop_duration = time.time() - start_time
            avg_runtime = (avg_runtime * avg_runtime_count + loop_duration) / (avg_runtime_count + 1)
            avg_runtime_count += 1
            rospy.loginfo(f"Average runtime: {avg_runtime:.3f} s, Runtime: {loop_duration:.3f} s, "
                          f"subgoal {command.subgoal_idx}, command age {(stamp_ns - command.stamp_ns) / 1e9:+.2f} s")

    def navigate(self, args: argparse.Namespace):
        rospy.loginfo("Starting navigation")
        
        closest_node_idx = args.start_node_idx
        assert -1 <= args.goal_node_idx < self.map_size, "Invalid goal index"
        if args.goal_node_idx == -1:
            args.goal_node_idx = self.map_size - 1
        if getattr(self, 'heading_align_estimator', None) is not None:
            if self.motion_model != 'odometry':
                raise ValueError('--heading-align requires --motion-model odometry')
            from placenav.heading_align import HeadingAlignConfig, HeadingAligner
            self.heading_aligner = HeadingAligner(
                self.place_recognition_querier.motion.node_yaw,
                HeadingAlignConfig(start_deg=args.heading_align_start_deg, done_deg=args.heading_align_done_deg,
                                   timeout=args.heading_align_timeout,
                                   fallback_after=args.heading_align_fallback_after,
                                   approach_distance=args.heading_align_approach_distance,
                                   approach_interval=args.heading_align_approach_interval,
                                   anchor_max_age=args.heading_align_anchor_max_age))
        if self.motion_model == 'odometry':
            self.goal_selector = ProgressSubgoalSelector(
                self.place_recognition_querier.motion, args.goal_node_idx,
                mode=args.subgoal_update, lookahead=args.lookahead,
                threshold=args.pass_threshold, confirmations=args.pass_confirmations,
                min_local_mass=args.pass_local_mass,
                final_tolerance=args.final_goal_tolerance,
                evaluation_config=self.goal_evaluation_config,
                recovery_distance=args.goal_recovery_distance,
                recovery_threshold=args.goal_recovery_threshold,
                turn_check_start_deg=args.turn_check_start_deg, turn_required_ratio=args.turn_required_ratio,
                arrival_gate=getattr(getattr(self, 'heading_aligner', None), 'gate', None))
            if self.local_pose_enabled:
                from placenav.local_pose import LocalPoseConfig, LocalPoseTracker
                self.local_pose_tracker = LocalPoseTracker(
                    self.place_recognition_querier.motion,
                    LocalPoseConfig(translation_noise=args.odom_noise))

        # Initialize iterative average calculation for runtime
        avg_runtime = 0
        avg_runtime_count = 0

        first_pass = True
        reached_goal = False
        rate = self.frame_gate  # rate.sleep() = wait for the next camera frame
        last_attempted_image_stamp = None
        while not rospy.is_shutdown():

            start_time = time.time()

            with self.obs_lock:
                context = copy.deepcopy(self.context_queue)
            
            if len(context) >= self.context_size + 1:

                current_obs = context[-1]['vpr_img'].to(self.device)
                current_obs_timestamp = context[-1]['timestamp']
                odometry = None
                if self.motion_model == 'odometry':
                    stamp_ns = current_obs_timestamp.to_nsec()
                    if stamp_ns in (self._last_localization_stamp, last_attempted_image_stamp):
                        rate.sleep()
                        continue
                    if (self._last_localization_stamp is not None and
                            stamp_ns < self._last_localization_stamp):
                        self.place_recognition_querier.reset_odometry()
                        if self.local_pose_tracker is not None:
                            self.local_pose_tracker.invalidate('IMAGE_TIME_DISCONTINUITY')
                        self._last_odom_epoch = None
                    last_attempted_image_stamp = stamp_ns
                    odometry = self._image_odometry(stamp_ns)
                    if odometry is None:
                        if rospy.is_shutdown() or self._terminal_stop_sent:
                            return
                        rate.sleep()
                        continue
                # Cat the context images along the channel dimension
                context = torch.cat([obs['img'] for obs in context], dim=1).to(self.device)

                if args.subgoal_mode == 'place_recognition':
                    
                    # Place recognition with Bayesian filter
                    if args.filter_mode == 'bayesian':
                        if first_pass:
                            closest_node_idx, score = self.place_recognition_querier.initialize_model(
                                current_obs, odometry)
                            first_pass = False
                        elif self.motion_model == 'odometry':
                            closest_node_idx, score = self.place_recognition_querier.match(
                                current_obs, odometry)
                        else:
                            closest_node_idx, score = self.place_recognition_querier.match(current_obs)
                        if self.motion_model == 'odometry':
                            self._last_localization_stamp = current_obs_timestamp.to_nsec()

                    # Place recognition with sliding window filter
                    elif args.filter_mode == 'sliding_window':
                        start = max(closest_node_idx - args.window_radius, 0)
                        end = min(closest_node_idx + args.window_radius +1, args.goal_node_idx +1)
                        closest_node_idx = self.place_recognition_querier.match(current_obs, start, end)

                    else:
                        raise ValueError(f"Filter mode {args.filter_mode} not recognized for subgoal mode {args.subgoal_mode}")
                    
                    # How many nodes ahead from closest node to choose the subgoal
                    if self.goal_selector is not None:
                        previous_goal = self.goal_selector.subgoal
                        if getattr(self, 'heading_aligner', None) is not None:
                            with self.obs_lock:
                                align_image = self._raw_frames.get(current_obs_timestamp.to_nsec())
                            self.heading_aligner.new_cycle(
                                lambda node, image=align_image: self._measure_heading(image, node),
                                odometry.pose[2], current_obs_timestamp.to_sec(),
                                previous_goal, self._remaining_to(previous_goal))
                        subgoal_idx, reached_goal = self.goal_selector.update(
                            closest_node_idx, current_obs_timestamp.to_nsec())
                        if getattr(self, 'heading_aligner', None) is not None:
                            self._publish_heading_align(
                                current_obs_timestamp, odometry,
                                self.heading_aligner.finish_cycle(subgoal_idx, reached_goal),
                                closest_node_idx, subgoal_idx)
                        if previous_goal != subgoal_idx:
                            rospy.loginfo('Subgoal %s -> %s (%s, %s)', previous_goal,
                                          subgoal_idx, self.goal_selector.status,
                                          self.goal_selector.probabilities)
                        if self.goal_selector.status == 'REMOTE_BELIEF':
                            rospy.logwarn_throttle(5, 'Goal held: belief outside metric goal neighborhood')
                    else:
                        subgoal_idx = min(closest_node_idx + args.lookahead, args.goal_node_idx)
                        reached_goal = closest_node_idx == args.goal_node_idx
                    if self.motion_model == 'odometry':
                        if self.local_pose_tracker is not None:
                            from placenav.local_pose_ros import goal_pose_message
                            self.local_pose_tracker.update(closest_node_idx, odometry, self._last_odom_epoch)
                            self._apply_heading_measurements()
                            if self.local_pose_tracker.correct_subgoal_switch(
                                    self.goal_selector, previous_goal, closest_node_idx,
                                    enabled=args.local_pose_reset):
                                rospy.loginfo('Local pose XY anchor -> node %s (%s); heading retained',
                                              self.local_pose_tracker.anchor_node,
                                              self.local_pose_tracker.status)
                                self._request_heading(current_obs_timestamp)
                            elif self.local_pose_tracker.correct_recovery(
                                    self.goal_selector, closest_node_idx, enabled=args.local_pose_reset):
                                rospy.logwarn('Local pose XY reference corrected near node %s after recovery; heading retained',
                                              self.local_pose_tracker.anchor_node)
                            self.local_pose_pub.publish(goal_pose_message(
                                self.local_pose_tracker, closest_node_idx, subgoal_idx,
                                current_obs_timestamp, self._last_odom_epoch))
                        metrics = evaluate_goal(self.place_recognition_querier.motion,
                                                subgoal_idx, self.goal_evaluation_config)
                        evaluation_msg = GoalEvaluation(**metrics)
                        evaluation_msg.query_timestamp = current_obs_timestamp
                        evaluation_msg.current_node_idx = closest_node_idx
                        evaluation_msg.subgoal_idx = subgoal_idx
                        evaluation_msg.subgoal_update = args.subgoal_update
                        evaluation_msg.odometry_epoch = self._last_odom_epoch
                        evaluation_msg.position_tolerance = self.goal_evaluation_config.position_tolerance
                        evaluation_msg.yaw_tolerance = self.goal_evaluation_config.yaw_tolerance
                        evaluation_msg.neighborhood_radius = self.goal_evaluation_config.neighborhood_radius
                        selector = self.goal_selector
                        evaluation_msg.selection_status = selector.status
                        evaluation_msg.decision_goal_idx = selector.decision_goal_idx
                        evaluation_msg.decision_score = selector.decision_score
                        evaluation_msg.confirmation_count = selector.count
                        evaluation_msg.recovery_candidate_idx = (
                            selector.recovery_candidate[0] if selector.recovery_candidate else -1)
                        evaluation_msg.recovery_confirmation_count = selector.recovery_count
                        evaluation_msg.recovery_forward_score = selector.probabilities['forward']
                        evaluation_msg.recovery_backward_score = selector.probabilities['backward']
                        self.goal_evaluation_pub.publish(evaluation_msg)

                    # Predict the waypoints to subgoal
                    if getattr(self, 'nav_role', 'full') == 'localization':
                        # The waypoint node (other machine) predicts and publishes them.
                        goal_pose = (self._waypoint_goal_pose(subgoal_idx, odometry)
                                     if self.wp_goal_pose and not reached_goal else None)
                        self._publish_subgoal_command(current_obs_timestamp, closest_node_idx,
                                                      subgoal_idx, reached_goal, goal_pose)
                        waypoints = None
                    elif reached_goal:
                        waypoints = np.empty((0, 2))
                    else:
                        sg_img = self.topomap_images[subgoal_idx].to(self.device)
                        goal_pose = (self._waypoint_goal_pose(subgoal_idx, odometry)
                                     if getattr(self, 'wp_goal_pose', False) else None)
                        with torch.no_grad():
                            if goal_pose is None:
                                _, waypoints = self.waypoint_model(context, sg_img)
                            else:
                                _, waypoints = self.waypoint_model(context, sg_img, goal_pose=goal_pose)
                        waypoints = to_numpy(waypoints[0])

                elif args.subgoal_mode == 'temporal_distance':
                    if args.filter_mode == 'bayesian':
                        raise NotImplementedError("Temporal distance subgoal mode cannot be used with the Bayesian filter")

                    # The regular GNM approach
                    elif args.filter_mode == 'sliding_window':
                        start = max(closest_node_idx - args.window_radius, 0)
                        end = min(closest_node_idx + args.window_radius +1, args.goal_node_idx +1)

                        distances = []
                        waypoints_candidates = []      
                        for sg_idx in range(start, end):
                            sg_img = self.topomap_images[sg_idx].to(self.device)
                            with torch.no_grad():
                                    dist, waypoint = self.waypoint_model(context, sg_img)

                            distances.append(to_numpy(dist[0]))
                            waypoints_candidates.append(to_numpy(waypoint[0]))

                        # look for closest node
                        closest_node = np.argmin(distances)

                        # choose subgoal and output waypoints
                        if distances[closest_node] > args.close_threshold:
                            sg_idx = closest_node
                        else:
                            sg_idx = min(closest_node + 1, len(waypoints_candidates) - 1)

                        waypoints = waypoints_candidates[sg_idx]
                            
                        # 'closest_node' is the index of the subgoal in the window,
                        # so we need to add 'start' to get the index in the topomap
                        closest_node_idx = start + closest_node
                        subgoal_idx = start + sg_idx
                        reached_goal = closest_node_idx == args.goal_node_idx
                    else:
                        raise ValueError(f"Filter mode {args.filter_mode} not recognized for subgoal mode {args.subgoal_mode}")
                else:
                    raise ValueError(f"Subgoal mode {args.subgoal_mode} not recognized")

                if waypoints is not None and not np.isfinite(waypoints).all():
                    rospy.logerr_throttle(2.0, "Non-finite waypoint prediction; not publishing path")
                    rate.sleep()
                    continue
                # Official ViNT/NoMaD/OmniVLA-edge actions are normalized displacements, not
                # meters. Preserve legacy GNM behavior; scale only configured models.
                if waypoints is not None:
                    waypoints[:, :2] *= self.waypoint_scale

                # Publish the waypoint
                if waypoints is not None and not reached_goal:
                    chosen_waypoint = waypoints[args.target_waypoint_idx]
                    waypoint_msg = Float32MultiArray()
                    waypoint_msg.data = chosen_waypoint
                    self.waypoint_pub.publish(waypoint_msg)

                # Update the average runtime
                loop_duration = time.time() - start_time
                avg_runtime = (avg_runtime * avg_runtime_count + loop_duration) / (avg_runtime_count + 1)
                avg_runtime_count += 1
                rospy.loginfo(f"Average runtime: {avg_runtime:.3f} s, Runtime: {loop_duration:.3f} s")

                # Publish information for visualization (the path adapter follows these
                # waypoints; with --nav-role localization the waypoint node publishes them)
                viz_msg = None
                if waypoints is not None:
                    viz_msg = Viz()
                    viz_msg.query_timestamp = current_obs_timestamp
                    viz_msg.subgoal_idx = subgoal_idx
                    viz_msg.waypoints = waypoints_to_ros_msg(waypoints)

                diagnostics = getattr(getattr(self, 'place_recognition_querier', None), "last_diagnostics", None)
                if diagnostics is not None:
                    diagnostics_msg = LocalizationDiagnostics()
                    diagnostics_msg.query_timestamp = current_obs_timestamp
                    diagnostics_msg.current_node_idx = closest_node_idx
                    diagnostics_msg.subgoal_idx = subgoal_idx
                    diagnostics_msg.cosplace_top1_node_idx = diagnostics["cosplace_top1_node_idx"]
                    diagnostics_msg.cosplace_top2_node_idx = diagnostics["cosplace_top2_node_idx"]
                    diagnostics_msg.cosplace_top1_score = diagnostics["cosplace_top1_score"]
                    diagnostics_msg.cosplace_top2_score = diagnostics["cosplace_top2_score"]
                    diagnostics_msg.cosplace_score_margin = diagnostics["cosplace_score_margin"]
                    diagnostics_msg.bayesian_belief_max = diagnostics["bayesian_belief_max"]
                    diagnostics_msg.bayesian_belief_std = diagnostics["bayesian_belief_std"]
                    diagnostics_msg.bayesian_belief_entropy = diagnostics["bayesian_belief_entropy"]
                    self.localization_diagnostics_pub.publish(diagnostics_msg)
                if viz_msg is not None:
                    self.viz_pub.publish(viz_msg)

                # # subgoal image publishing
                # if subgoal_idx != self._last_subgoal_idx:
                #     img_path = self.topomap_img_dir / self.topomap_filenames[subgoal_idx]
                #     img = read_image(img_path)

                #     img_msg = bridge.cv2_to_imgmsg(img, encoding="rgb8")
                #     img_msg.header.stamp = current_obs_timestamp
                #     self.subgoal_pub.publish(img_msg)

                #     self._last_subgoal_idx = subgoal_idx

                if reached_goal:
                    self._goal_reached = True
                    self.publish_terminal_stop()
                    rospy.loginfo("Reached goal. Stopping...")
                    return
                self.goal_pub.publish(False)
                
                rate.sleep()
            else:
                rate.sleep()  # context not filled yet: wait for frames instead of spinning

if __name__ == '__main__':
    args = parser.parse_args()

    placenav_node = PlaceNavNode(args)
    try:
        if placenav_node.nav_role == 'waypoint':
            placenav_node.navigate_waypoints(args)
        else:
            placenav_node.navigate(args)
        if placenav_node._goal_reached and not rospy.is_shutdown():
            # Keep the terminal latch available to late/restarted bridge subscribers.
            rospy.spin()
    finally:
        placenav_node.publish_terminal_stop()
