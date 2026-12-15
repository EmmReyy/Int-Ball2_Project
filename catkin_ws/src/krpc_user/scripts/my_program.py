#!/usr/bin/python3
# -*- coding:utf-8 -*-
import json
import math
import itertools
import threading
import rospy
import actionlib
from geometry_msgs.msg import WrenchStamped
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from geometry_msgs.msg import PoseStamped
from krpc_ib2_msgs.srv import MissionStart, MissionFinished, CheckPoints
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType
from ib2_msgs.msg import Navigation
from ib2_msgs.msg import Navigation, CtlStatus

class UserTemplate:

    def __init__(self):
        rospy.init_node('krpc_user')
        self.wrench_pub = rospy.Publisher('/ctl/wrench', WrenchStamped, queue_size=1)

        self.rate = rospy.Rate(20)
        self.__command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self.__checkpoint_client = actionlib.SimpleActionClient('/event/checkpoint_passed', CheckpointPassedAction)

        self.__mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self.__mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self.__checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self.current_position = None
        self.current_orientation = None
        self.current_angular_velocity = None
        self.current_velocity = None

        self.ctl_type = None
        self.last_nav_time = None
        self.nav_status = None
        self.status_sub = rospy.Subscriber('/ctl/status', CtlStatus, self.__status_callback, queue_size=1)

        self.navigation_sub = rospy.Subscriber('/sensor_fusion/navigation',Navigation,self.__nav_callback,queue_size=1)

        self.__subscriber_start = rospy.Subscriber('/ib2_user/start', UserLogic, self.__callback_start)

        self.__stop_processing_server = rospy.Service('/ib2_user/stop', StopProcessingUserNode, self.__stop_processing)

        self.__started = False
        self.__action_active = False
        self.stop_requested = False
        self.stop_lock = threading.Lock()
        self.__checkpoint_action_active = False

        #NEED MORE RIGOR WHEN TREATING TAGRETS AS PASSED
        self.mission_start_time = None
        self.mission_time_limit = 300.0

        self.checkpoint_hold_duration = 1.0
        self.checkpoint_hold_timeout = 15.0
        self.checkpoint_action_timeout = 5.0

        self.camera_offset_body = [0.14, 0.0, 0.0]

        self.expected_checkpoint_ids = set()
        self.passed_checkpoint_ids = set()
        self.goalpoint_id = None

        rospy.set_param('/ib2_user/ready', True)

    def __status_callback(self, msg):
        if msg.type.type != self.ctl_type:
            rospy.loginfo('ctl status type: %s -> %d', self.ctl_type, msg.type.type)
        self.ctl_type = msg.type.type

    def __notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start')

        # timestamp the request, not the time spent waiting for the service
        request_time = rospy.get_time()
        res = self.__mission_start()

        if res.success:
            self.mission_start_time = request_time
            rospy.loginfo(
                'local mission timer anchored at %.3f',
                self.mission_start_time
            )
        else:
            self.mission_start_time = None

        rospy.loginfo(
            'mission_start result: success=%s message=%s',
            res.success, res.message
        )
        return res.success

    def __notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished')
        res = self.__mission_finished()
        rospy.loginfo('mission_finished result: success=%s message=%s', res.success, res.message)
        return res.success

    #does not include my scoring band aware method
    '''
    def __notify_checkpoint_passed(self, target):
        checkpoint_id = target['checkpoint_id']
        rospy.loginfo('notify checkpoint_id=%d passed', checkpoint_id)
        
        self.__checkpoint_client.wait_for_server()
        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)

        start = rospy.get_time()

        while not rospy.is_shutdown():
            self.__move_bot(target)
            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.05)):
                result = self.__checkpoint_client.get_result()
                rospy.loginfo('checkpoint_passed result: %s', result)
                return result.success

            if rospy.get_time() - start > 5.0:
                break   
            
        if rospy.is_shutdown():
            self.__checkpoint_client.cancel_goal()
            rospy.logwarn('checkpoint_passed action cancelled by node shutdown')
        return False
    '''

    def __notify_checkpoint_passed(self, target):
        checkpoint_id = target['checkpoint_id']

        # require one continuous second inside all scoring conditions
        if not self.__wait_for_checkpoint_window(target):
            rospy.logwarn('CP %d failed local scoring pre-check', checkpoint_id)
            return False

        if not self.__checkpoint_client.wait_for_server(rospy.Duration(5.0)):
            rospy.logerr('checkpoint_passed action server unavailable')
            return False

        rospy.loginfo('requesting checkpoint judgment for CP %d', checkpoint_id)

        goal = CheckpointPassedGoal()
        goal.checkpoint_id = checkpoint_id
        self.__checkpoint_client.send_goal(goal)

        start = rospy.get_time()

        while not rospy.is_shutdown():

            # keep the robot stable while the judge evaluates it
            self.__move_bot(target)

            if self.__checkpoint_client.wait_for_result(rospy.Duration(0.05)):
                result = self.__checkpoint_client.get_result()

                if result is None:
                    rospy.logerr('CP %d returned an empty result', checkpoint_id)
                    return False

                rospy.loginfo(
                    'CP %d judge result: success=%s message=%s',
                    checkpoint_id, result.success, result.message
                )

                return result.success

            if (rospy.get_time() - start > self.checkpoint_action_timeout or
                self.__mission_time_remaining() <= 0.0):
                break

        self.__checkpoint_client.cancel_goal()

        stopped = self.__checkpoint_client.wait_for_result(
            rospy.Duration(2.0)
        )

        if not stopped:
            rospy.logerr('CP %d action did not confirm cancellation', checkpoint_id)
        else:
            rospy.logwarn('CP %d checkpoint judgment timed out and was cancelled',
                        checkpoint_id)

        return False

    def __get_checkpoint_id(self, checkpoint):
        for key in ('checkpoint_id', 'checkpointid', 'id'):
            if key in checkpoint:
                return int(checkpoint[key])
        return None

    def __resolve_first_checkpoint_target(self):
        default_target = {
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
        }
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return default_target

        try:
            payload = json.loads(res.message)
            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))

            checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]
            if not checkpoints:
                rospy.logwarn('No checkpoints found in payload')
                return default_target

            checkpoint = min(checkpoints, key=self.__get_checkpoint_id)
            position = checkpoint.get('position', default_target['position'])

            if not (isinstance(position, list) and len(position) >= 3):
                rospy.logwarn('Invalid checkpoint position format')
                return default_target

            quaternion = default_target['quaternion']
            attitude = checkpoint.get('attitude')
            if isinstance(attitude, dict):
                attitude_quaternion = attitude.get('quaternion')
                if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                    quaternion = attitude_quaternion

            return {
                'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                'position': [float(position[0]), float(position[1]), float(position[2])],
                'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])],
            }
        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)

        return default_target

    def __move_to_checkpoint(self, checkpoint_target):
        position = checkpoint_target['position']
        quaternion = checkpoint_target['quaternion']
        rospy.loginfo(
            'moving to checkpoint_id=%d: x=%.3f y=%.3f z=%.3f qx=%.4f qy=%.4f qz=%.4f qw=%.4f',
            checkpoint_target['checkpoint_id'],
            position[0], position[1], position[2],
            quaternion[0], quaternion[1], quaternion[2], quaternion[3]
        )

        target = PoseStamped()
        target.pose.position.x = position[0]
        target.pose.position.y = position[1]
        target.pose.position.z = position[2]
        target.pose.orientation.x = quaternion[0]
        target.pose.orientation.y = quaternion[1]
        target.pose.orientation.z = quaternion[2]
        target.pose.orientation.w = quaternion[3]

        command_type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)
        goal = CtlCommandGoal(target=target, type=command_type)
        self.__action_active = True
        try:
            self.__command.send_goal(goal)
            while not rospy.is_shutdown():
                if self.__command.wait_for_result(rospy.Duration(0.2)):
                    result = self.__command.get_result()
                    rospy.loginfo('move command result: %s', result)
                    return result.type == CtlCommandResult.TERMINATE_SUCCESS
            if rospy.is_shutdown():
                self.__command.cancel_goal()
                rospy.logwarn('move command cancelled by node shutdown')
            return False
        finally:
            self.__action_active = False

    #mine: to check what level was acheived when trget reached, as in how close to the g spot
    def __get_band_level(self, value, bands, limit_key):
        level = 0

        try:
            for band in bands:
                limit = float(band[limit_key])
                band_level = int(band['level'])

                if value <= limit:
                    level = max(level, band_level)

        except (KeyError, TypeError, ValueError):
            return 0

        return level

    #mine: caluclate at target
    def __calculate_checkpoint_metrics(self, target):
        if (self.current_position is None or
            self.current_orientation is None or
            self.current_velocity is None or
            self.current_angular_velocity is None or
            self.last_nav_time is None):
            return None

        if rospy.get_time() - self.last_nav_time > 0.5:
            return None

        p = self.current_position
        o = self.current_orientation

        q_current = [o.x, o.y, o.z, o.w]

        # 1. position error
        position_error = math.sqrt(sum(
            (target['position'][i] - [p.x, p.y, p.z][i])**2
            for i in range(3)
        ))

        position_level = self.__get_band_level(
            position_error, target['score_bands'], 'radius'
        )

        # 2. camera centering
        # camera optical axis is body +X
        camera_axis = self.__rotate_vector(q_current, [1.0, 0.0, 0.0])

        # account for the camera's 0.14m mounting offset
        camera_offset = self.__rotate_vector(
            q_current, self.camera_offset_body
        )

        camera_origin = [
            p.x + camera_offset[0],
            p.y + camera_offset[1],
            p.z + camera_offset[2]
        ]

        marker_ray = [
            target['marker_position'][i] - camera_origin[i]
            for i in range(3)
        ]

        ray_norm = math.sqrt(sum(v*v for v in marker_ray))
        axis_norm = math.sqrt(sum(v*v for v in camera_axis))

        if ray_norm < 1e-8 or axis_norm < 1e-8:
            return None

        dot = sum(
            camera_axis[i] * marker_ray[i]
            for i in range(3)
        ) / (axis_norm * ray_norm)

        dot = max(-1.0, min(1.0, dot))
        centering_error = math.degrees(math.acos(dot))

        centering_level = self.__get_band_level(
            centering_error, target['centering_bands'], 'angle'
        )

        # 3. rotation about the camera line of sight (body +X)
        q_target = target['quaternion']

        q_error = self.__multiply_quats(
            [-q_current[0], -q_current[1],
            -q_current[2], q_current[3]],
            q_target
        )

        q_norm = math.sqrt(sum(v*v for v in q_error))

        if q_norm < 1e-8:
            return None

        q_error = [v / q_norm for v in q_error]

        if q_error[3] < 0.0:
            q_error = [-v for v in q_error]

        # extract the quaternion twist about the camera's X axis
        twist_norm = math.sqrt(q_error[0]**2 + q_error[3]**2)

        if twist_norm < 1e-8:
            roll_error = 180.0
        else:
            twist_x = q_error[0] / twist_norm
            twist_w = q_error[3] / twist_norm

            roll_angle = 2.0 * math.atan2(twist_x, twist_w)
            roll_angle = (roll_angle + math.pi) % (2.0 * math.pi) - math.pi

            roll_error = abs(math.degrees(roll_angle))

        roll_level = self.__get_band_level(
            roll_error, target['roll_bands'], 'angle'
        )

        # stability
        v = self.current_velocity
        w = self.current_angular_velocity

        linear_speed = math.sqrt(v.x**2 + v.y**2 + v.z**2)
        angular_speed = math.sqrt(w.x**2 + w.y**2 + w.z**2)

        overall_level = min(
            position_level,
            centering_level,
            roll_level
        )

        return {
        'position_error': position_error,
        'centering_error': centering_error,
        'roll_error': roll_error,
        'position_level': position_level,
        'centering_level': centering_level,
        'roll_level': roll_level,
        'overall_level': overall_level,
        'linear_speed': linear_speed,
        'angular_speed': angular_speed
    }

    #mine: im not sure if what we doing so far counts, cuz we supposed to hover for a sec. this makes sure of that
    #tho will leave unimplemented for now unles current method is insufficient
    def __wait_for_checkpoint_window(self, target):
        start = rospy.get_time()
        qualified_since = None
        last_metrics = None

        rate = rospy.Rate(20)

        while not rospy.is_shutdown():

            #stop means stop
            if self.stop_requested:
                rospy.logwarn(
                    'CP %d scoring hold interrupted by stop request',
                    target['checkpoint_id']
                )
                return False

            now = rospy.get_time()

            if self.__mission_time_remaining() <= 0.0:
                rospy.logwarn('Mission time expired during CP %d',
                            target['checkpoint_id'])
                return False

            if now - start > self.checkpoint_hold_timeout:
                rospy.logwarn('CP %d could not maintain scoring conditions',
                            target['checkpoint_id'])

                if last_metrics is not None:
                    rospy.logwarn(
                        'Last CP metrics: position=%.3f centering=%.2f '
                        'roll=%.2f levels=%d/%d/%d',
                        last_metrics['position_error'],
                        last_metrics['centering_error'],
                        last_metrics['roll_error'],
                        last_metrics['position_level'],
                        last_metrics['centering_level'],
                        last_metrics['roll_level']
                    )

                return False

            metrics = self.__calculate_checkpoint_metrics(target)

            if metrics is not None:
                last_metrics = metrics

                # keep correcting the pose while the one-second timer runs
                self.__move_bot(target)

                qualified = (
                    metrics['overall_level'] >= 1 and
                    metrics['linear_speed'] < self.velocity_tolerance and
                    metrics['angular_speed'] < self.angular_velocity_tolerance
                )

                if qualified:
                    if qualified_since is None:
                        qualified_since = now

                    held_time = now - qualified_since

                    rospy.loginfo_throttle(
                        0.5,
                        'CP %d | HOLD %.2f/%.2fs | LEVEL %d | '
                        'POS %.3f | CENTER %.2f deg | ROLL %.2f deg',
                        target['checkpoint_id'],
                        held_time,
                        self.checkpoint_hold_duration,
                        metrics['overall_level'],
                        metrics['position_error'],
                        metrics['centering_error'],
                        metrics['roll_error']
                    )

                    if held_time >= self.checkpoint_hold_duration:
                        rospy.loginfo(
                            'CP %d maintained scoring conditions for %.2f seconds '
                            '(predicted Lv%d)',
                            target['checkpoint_id'],
                            held_time,
                            metrics['overall_level']
                        )
                        return True

                else:
                    # any failed condition resets the one-second timer
                    qualified_since = None

            else:
                qualified_since = None

            rate.sleep()

        return False

    def __mission_time_remaining(self):
        if self.mission_start_time is None:
            return self.mission_time_limit

        elapsed = rospy.get_time() - self.mission_start_time
        return max(0.0, self.mission_time_limit - elapsed)
#==============================PATHFINDING=================================================

    '''
    This section is for determining most efficient routes. Distances between targets are calculated and a distance matrix 
    (which looks like an adjacency matrix) is constructed. Based on that distance matrix, two algortihms may be used to 
    determine the most efficient order of visits.

    The nearest neighbour approach traverses the targets based on which target is closest to the ball in that moment. Simple but
    sometimes causes unnecessary backtracks.

    The implemented and better approach is the Held-Karp approach. This approach buils a matrix of states that keep track of the 
    fastest order of traversals given the targets visited and an end target. 

    (the biggest issue right now is i misread instructions. supposed to starts at dock and end at goal (checkpoint_12) not 
    start at dock and end at dock. needs to be ammended)   
    '''

    def __get_checkpoint_targets(self):
        targets = []
        default_target = {
            'checkpoint_id': 1,
            'position': [0.0, 0.0, 0.0],
            'quaternion': [0.0, 0.0, 0.0, 1.0],
        }
        rospy.wait_for_service('/mission/get_checkpoints')
        res = self.__checkpoints()
        rospy.loginfo('get_checkpoints result: success=%s message=%s', res.success, res.message)
        if not res.success:
            return [], None

        try:
            payload = json.loads(res.message)
            checkpoints = payload.get('checkpoints', payload.get('Checkpoints', []))
            goalpoint_id = payload.get('goalpoint_id')
            checkpoints = [cp for cp in checkpoints if isinstance(cp, dict) and self.__get_checkpoint_id(cp) is not None]
            if not checkpoints:
                rospy.logwarn('No checkpoints found in payload')
                return [], None

            for checkpoint in checkpoints:
                position = checkpoint.get('position', default_target['position'])

                if not (isinstance(position, list) and len(position) >= 3):
                    rospy.logwarn('Invalid checkpoint position format')
                    return [], None

                #the assumption so far is that we reach target dead on always. no way that happen irl
                #now we pay attention to the scoring bands

                '''
                quaternion = [0.0, 0.0, 0.0, 1.0]
                attitude = checkpoint.get('attitude')
                
                if isinstance(attitude, dict):
                    attitude_quaternion = attitude.get('quaternion')
                    if isinstance(attitude_quaternion, list) and len(attitude_quaternion) >= 4:
                        quaternion = attitude_quaternion

                target = {
                    'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                    'position': [float(position[0]), float(position[1]), float(position[2])],
                    'quaternion': [float(quaternion[0]), float(quaternion[1]), float(quaternion[2]), float(quaternion[3])],
                }
                targets.append(target)
                '''
                attitude = checkpoint.get('attitude')
                marker_pose = checkpoint.get('marker_pose')

                if not isinstance(attitude, dict) or not isinstance(marker_pose, dict):
                    rospy.logerr('Missing attitude or marker_pose for CP %s',
                                self.__get_checkpoint_id(checkpoint))
                    return [], None

                quaternion = attitude.get('quaternion')
                marker_position = marker_pose.get('position')

                score_bands = checkpoint.get('score_bands')
                centering_bands = attitude.get('centering_bands')
                roll_bands = attitude.get('roll_bands')

                if not (isinstance(quaternion, list) and len(quaternion) >= 4):
                    rospy.logerr('Invalid target quaternion')
                    return [], None

                if not (isinstance(marker_position, list) and len(marker_position) >= 3):
                    rospy.logerr('Invalid marker position')
                    return [], None

                if not all(isinstance(b, list) and len(b) > 0 for b in (score_bands, centering_bands, roll_bands)):
                    rospy.logerr('Missing checkpoint scoring bands')
                    return [], None

                target = {
                    'checkpoint_id': self.__get_checkpoint_id(checkpoint),
                    'position': [float(position[0]), float(position[1]), float(position[2])],
                    'quaternion': [float(quaternion[0]), float(quaternion[1]),
                                float(quaternion[2]), float(quaternion[3])],
                    'marker_position': [float(marker_position[0]),
                                        float(marker_position[1]),
                                        float(marker_position[2])],
                    'score_bands': score_bands,
                    'centering_bands': centering_bands,
                    'roll_bands': roll_bands
                }

                targets.append(target)
            return targets, goalpoint_id

        except Exception as e:
            rospy.logwarn('Failed to parse checkpoints payload: %s', e)
            return [], None

    def __determine_distance(self, first, second):

        first = first['position']
        second = second['position']

        distance = math.sqrt(
            (second[0] - first[0])**2 +
            (second[1] - first[1])**2 +
            (second[2] - first[2])**2
        )

        return distance
    
    def __nav_callback(self, msg):

        self.current_velocity = msg.twist.linear
        self.current_angular_velocity = msg.twist.angular
        self.current_orientation = msg.pose.pose.orientation
        self.current_position = msg.pose.pose.position
        self.last_nav_time = rospy.get_time()
        self.nav_status = msg.status

    def __held_karp_approach(self, distances, goal_costs):

        best_order = []
        n_distances = len(distances)
        random_big_ahh_num = 9999999.0

        if n_distances == 0:
            return []

        states = [[random_big_ahh_num] * n_distances for _ in range(1 << n_distances)]
        saved_states = [[-1] * n_distances for _ in range(1 << n_distances)]

        states[1][0] = 0.0

        for state in range(1 << n_distances):

            if not (state & 1):
                continue

            for last in range(n_distances):

                if not (state & (1 << last)):
                    continue

                if states[state][last] == random_big_ahh_num:
                    continue

                for next_target in range(n_distances):

                    if state & (1 << next_target):
                        continue

                    new_state = state | (1 << next_target)
                    new_cost = states[state][last] + distances[last][next_target]

                    if new_cost < states[new_state][next_target]:

                        states[new_state][next_target] = new_cost
                        saved_states[new_state][next_target] = last

        complete_state = (1 << n_distances) - 1

        best_cost = random_big_ahh_num
        best_last = -1

        if n_distances == 1:
            return [0]

        for last in range(1, n_distances):

            total_cost = states[complete_state][last] + goal_costs[last]

            if total_cost < best_cost:
                best_cost = total_cost
                best_last = last

        if best_last == -1:
            return []

        mask = complete_state
        last = best_last

        while last != 0:

            best_order.append(last)

            previous = saved_states[mask][last]

            mask ^= (1 << last)
            last = previous

        best_order.append(0)

        best_order.reverse()

        return best_order

    #I AM NOT SURE IF THE ACTUAL WEBSIM USES THE SAME JSON LAYOUT. IF IT DONT NOW WELL KNOW
    def __determine_route(self):
        targets, goal_id = self.__get_checkpoint_targets()
        if not targets:
            return []

        #store the checkpoint list for mission completion checks
        self.expected_checkpoint_ids = {
            t['checkpoint_id'] for t in targets
        }

        #store and validate the goalpoint
        if goal_id is None:
            rospy.logerr('GoalPoint ID missing from checkpoint payload')
            return []

        try:
            goal_id = int(goal_id)
        except (TypeError, ValueError):
            rospy.logerr('Invalid GoalPoint ID: %s', goal_id)
            return []

        if goal_id not in self.expected_checkpoint_ids:
            rospy.logerr(
                'GoalPoint %s is not in checkpoint list: %s',
                goal_id, sorted(self.expected_checkpoint_ids)
            )
            return []

        self.goalpoint_id = goal_id

        goal = None
        others = []
        for t in targets:
            if goal is None and t['checkpoint_id'] == goal_id:
                goal = t
            else:
                others.append(t)

        p = self.current_position
        start_pos = [p.x, p.y, p.z] if p is not None else [0.2, 0.0, 0.0]  # dock fallback
        nodes = [{'checkpoint_id': None, 'position': start_pos}] + others
        n = len(nodes)

        distances = [[0.0] * n for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                d = self.__determine_distance(nodes[i], nodes[j])
                distances[i][j] = d
                distances[j][i] = d

        goal_costs = [self.__determine_distance(node, goal) if goal else 0.0 for node in nodes]

        best_order = self.__held_karp_approach(distances, goal_costs)
        route = [nodes[i] for i in best_order[1:]]   # skip node 0, it's the start
        if goal:
            route.append(goal)
        return route
#==========================================================================================


#=========================== PROBE (big brain shit riht here) ===========================

    def __snapshot(self):
        # copy values out so later nav messages can't change them under us
        p = self.current_position
        o = self.current_orientation
        v = self.current_velocity
        w = self.current_angular_velocity
        return ([p.x, p.y, p.z], [o.x, o.y, o.z, o.w], [v.x, v.y, v.z], [w.x, w.y, w.z])

    def __ctl_type(self):
        try:
            return rospy.wait_for_message('/ctl/status', CtlStatus, timeout=1.0).type.type
        except rospy.ROSException:
            return None

    def __rotvec(self, qa, qb):
        # rotation from qa to qb, in qa's body frame (same math as __calculate_error_rot)
        e = self.__multiply_quats([-qa[0], -qa[1], -qa[2], qa[3]], qb)
        if e[3] < 0:
            e = [-c for c in e]
        s = math.sqrt(e[0]**2 + e[1]**2 + e[2]**2)
        if s < 1e-9:
            return [0.0, 0.0, 0.0]
        angle = 2.0 * math.atan2(s, e[3])
        return [angle * c / s for c in e[:3]]

    def __pulse(self, force, torque, duration):
        # push for `duration`, then push the OPPOSITE way for `duration`.
        # Ends roughly at rest. Returns a snapshot taken at peak speed (the midpoint).
        rate = rospy.Rate(20)
        mid = None
        for sign in (1.0, -1.0):
            start = rospy.get_time()
            while rospy.get_time() - start < duration and not rospy.is_shutdown():
                self.__wrench_it(sign * force[0], sign * force[1], sign * force[2],
                                 sign * torque[0], sign * torque[1], sign * torque[2])
                rate.sleep()
            if mid is None:
                mid = self.__snapshot()
        #self.__wrench_it(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        rospy.sleep(1.0)
        return mid

    def __probe(self):
        while self.current_position is None and not rospy.is_shutdown():
            rospy.sleep(0.1)
        rospy.loginfo('PROBE ctl status at start: %s', self.__ctl_type())

        # TEST 1: torque about body +Z (should yaw the ball, positive = counterclockwise seen from above)
        _, q0, _, _ = self.__snapshot()
        mid = self.__pulse([0.0, 0.0, 0.0], [0.0, 0.0, 0.01], 1.0)
        _, q1, _, _ = self.__snapshot()
        rot = self.__rotvec(q0, q1)
        rospy.loginfo('PROBE T1 torque +Z: rotation (body, deg) = %s', [round(math.degrees(c), 1) for c in rot])
        rospy.loginfo('PROBE T1 angvel at peak = %s, ctl=%s', mid[3], self.__ctl_type())

        # TEST 2: force along body +X, now that the ball is yawed
        p0, q0, _, _ = self.__snapshot()
        predicted = self.__rotate_vector(q0, [1.0, 0.0, 0.0])   # where body +X points in the world
        mid = self.__pulse([0.1, 0.0, 0.0], [0.0, 0.0, 0.0], 2.0)
        p1, _, _, _ = self.__snapshot()
        disp = [p1[i] - p0[i] for i in range(3)]
        dmag = math.sqrt(disp[0]**2 + disp[1]**2 + disp[2]**2)
        rospy.loginfo('PROBE T2 body+X in world = %s', [round(c, 3) for c in predicted])
        rospy.loginfo('PROBE T2 displacement    = %s  |d| = %.3f m', [round(c, 3) for c in disp], dmag)
        rospy.loginfo('PROBE T2 twist.linear at peak = %s, ctl=%s', mid[2], self.__ctl_type())

        # TEST 3: torque about body +X while yawed (tells us the frame of twist.angular)
        _, q0, _, _ = self.__snapshot()
        predicted = self.__rotate_vector(q0, [1.0, 0.0, 0.0])
        mid = self.__pulse([0.0, 0.0, 0.0], [0.01, 0.0, 0.0], 1.0)
        rospy.loginfo('PROBE T3 body+X axis in world = %s', [round(c, 3) for c in predicted])
        rospy.loginfo('PROBE T3 angvel at peak       = %s', mid[3])

        # TEST 4: does saturation keep the DIRECTION of the force?
        p0, q0, _, _ = self.__snapshot()
        self.__pulse([0.8, 0.4, 0.0], [0.0, 0.0, 0.0], 2.0)
        p1, _, _, _ = self.__snapshot()
        disp = [p1[i] - p0[i] for i in range(3)]
        d_body = self.__rotate_vector([-q0[0], -q0[1], -q0[2], q0[3]], disp)
        rospy.loginfo('PROBE T4 asked %.1f deg, got %.1f deg (body), |d|=%.3f m',
                      math.degrees(math.atan2(0.4, 0.8)),
                      math.degrees(math.atan2(d_body[1], d_body[0])),
                      math.sqrt(sum(c * c for c in disp)))

        for f in (0.1, 0.2, 0.4, 0.8):
            p0, _, _, _ = self.__snapshot()
            self.__pulse([f, 0.0, 0.0], [0.0, 0.0, 0.0], 2.0)
            p1, _, _, _ = self.__snapshot()
            d = math.sqrt(sum((p1[i] - p0[i]) ** 2 for i in range(3)))
            rospy.loginfo('PROBE SWEEP F=%.2f N |d|=%.3f m -> m_eff=%.2f kg', f, d, f * 4.0 / d)    

    #ELVIS: if you need to check the max force use this oui oui
    def __probe_caps(self):
        while self.current_position is None and not rospy.is_shutdown():
            rospy.sleep(0.1)
        s, t = 1.0 / math.sqrt(2.0), 1.0 / math.sqrt(3.0)
        dirs = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (s, s, 0), (s, 0, s), (0, s, s), (t, t, t)]
        for r in (0.10, 0.14):
            for u in dirs:
                p0, q0, _, _ = self.__snapshot()
                self.__pulse([r * u[0], r * u[1], r * u[2]], [0.0, 0.0, 0.0], 2.0)
                p1, _, _, _ = self.__snapshot()
                d = self.__rotate_vector([-q0[0], -q0[1], -q0[2], q0[3]], [p1[i] - p0[i] for i in range(3)])
                n = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
                cos_a = (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) / max(n, 1e-9)
                rospy.loginfo('PROBE REGION asked %.2f N dir=(%.2f %.2f %.2f): got %.3f N, %.0f deg off',
                              r, u[0], u[1], u[2], n * 3.6 / 4.0,
                              math.degrees(math.acos(max(-1.0, min(1.0, cos_a)))))
                self.__pulse([-r * u[0], -r * u[1], -r * u[2]], [0.0, 0.0, 0.0], 2.0)  # fly back

        for tq in (0.01, 0.02, 0.03, 0.04):
            _, q0, _, _ = self.__snapshot()
            self.__pulse([0.0, 0.0, 0.0], [0.0, 0.0, tq], 1.0)
            _, q1, _, _ = self.__snapshot()
            rospy.loginfo('PROBE TSWEEP tau=%.2f N*m rotated %.1f deg (linear would be %.1f)',
                          tq, math.degrees(self.__rotvec(q0, q1)[2]), 34.0 * tq / 0.01)

#==============================MOVEMENT====================================================

    '''
    The intball2 provides ctl/wrench which allows a deeper way to move the intball. The important bits are force and torque
    which push and rotate the ball.

    We use a PD controller thingy (look it up). Farther it is from target faster it goes. 

    To make the ball go we need to find the translation error and rotation aerr (in quaternions) of the balls pose and the 
    targets pose so we can construct the vectors and determine the force and torque to "wrench"

    So far the fucntions for the translational error and quaternion errors can now be determined. During runs, the values return
    seem to be correct, tho actual implmentaion and tests are needed

    '''

    #the values too sensitive, calibrate further, kys
    #SHOUT OUT ANNN
    #2.0 * math.sqrt(1 * kp)  
    p_term_pos = 0.3
    d_term_pos = 1.9
 
    p_term_rot = 0.3
    d_term_rot = 0.3

    pos_tolerance = 0.07
    rot_tolerance = 0.1

    max_force = 0.12    
    max_torque = 0.015

    velocity_tolerance = .03
    angular_velocity_tolerance = 0.03

    #sometimes it no go when should go, if that case, stop going
    move_timeout = 60.0


    #new shit, under investigation
    max_linear_speed = 0.30
    braking_accel = 0.012
    velocity_gain = 8.0

    max_angular_speed = 0.30
    rot_braking_accel = 0.08
    rot_velocity_gain = 0.10

    #helperssss 
    def __multiply_quats(self, a, b):
        #same procedure as the one i had in rot calc
        return [a[3]*b[0] + a[0]*b[3] + a[1]*b[2] - a[2]*b[1],
                a[3]*b[1] - a[0]*b[2] + a[1]*b[3] + a[2]*b[0],
                a[3]*b[2] + a[0]*b[1] - a[1]*b[0] + a[2]*b[3],
                a[3]*b[3] - a[0]*b[0] - a[1]*b[1] - a[2]*b[2]]

    def __rotate_vector(self, q, v):
        #to rotate a vector by a quat you gotta "sandwihc"
        q_conj = [-q[0], -q[1], -q[2], q[3]]
        return self.__multiply_quats(self.__multiply_quats(q, [v[0], v[1], v[2], 0.0]), q_conj)[:3]

    def __clamp_vec(self, v, limit):
        n = math.sqrt(v[0]**2 + v[1]**2 + v[2]**2)
        if n > limit:
            return [c * limit / n for c in v]
        return v


    #this function is for publishing the force and torque to the ball
    def __wrench_it(self, fx, fy, fz, tx, ty, tz):
        with self.stop_lock:
            #NEW: the rule encluded something about stopping after completion. this here to make sure it dont
            if self.stop_requested:
                fx = fy = fz = 0.0
                tx = ty = tz = 0.0

            wrench = WrenchStamped()
            wrench.header.stamp = rospy.Time.now()
            wrench.header.frame_id = "body"

            wrench.wrench.force.x = fx
            wrench.wrench.force.y = fy
            wrench.wrench.force.z = fz

            wrench.wrench.torque.x = tx
            wrench.wrench.torque.y = ty
            wrench.wrench.torque.z = tz

            self.wrench_pub.publish(wrench)

    def __force_clamp(self, val):

        safe_val = self.max_force if (val > self.max_force) else (-self.max_force if (val < -self.max_force) else val)

        return safe_val

    def __torque_clamp(self, val):
        #limit how much can i rotate oui oui
        safe_val = self.max_torque if (val > self.max_torque) else (-self.max_torque if (val < -self.max_torque) else val)

        return safe_val
    
    def __calcluate_error_pos(self, target):

        target_pos = target["position"]
        error_pos = []

        error_pos.append((target_pos[0] - self.current_position.x))
        error_pos.append((target_pos[1] - self.current_position.y))
        error_pos.append((target_pos[2] - self.current_position.z))
                
        return error_pos

    def __calculate_error_rot(self, target):

        #the orientation of the AR marker at the checkpoint
        marker_orient = target["quaternion"]

        #since quaternions are imaginary numbers, get conjugate
        current_inverted = [-self.current_orientation.x, -self.current_orientation.y, -self.current_orientation.z, self.current_orientation.w,]

        #hold the porduct of the current and target quats
        quat_prod = []


        #x
        quat_prod.append( current_inverted[3]* marker_orient[0] +
                          current_inverted[0]* marker_orient[3] +
                          current_inverted[1]* marker_orient[2] - 
                          current_inverted[2]* marker_orient[1] )

        #y
        quat_prod.append( current_inverted[3]* marker_orient[1] -
                          current_inverted[0]* marker_orient[2] +
                          current_inverted[1]* marker_orient[3] +
                          current_inverted[2]* marker_orient[0] )

        #z
        quat_prod.append( current_inverted[3]* marker_orient[2] +
                          current_inverted[0]* marker_orient[1] -
                          current_inverted[1]* marker_orient[0] +
                          current_inverted[2]* marker_orient[3] )

        #w
        quat_prod.append( current_inverted[3]* marker_orient[3] -
                          current_inverted[0]* marker_orient[0] -
                          current_inverted[1]* marker_orient[1] -
                          current_inverted[2]* marker_orient[2] )

        #ROS publishes quats normalized so we gotta normalize too
        norm = math.sqrt(quat_prod[0]**2 + quat_prod[1]**2 + quat_prod[2]**2 + quat_prod[3]**2)

        #at some point it might as well be 0
        if norm < 1e-8:
            return [0.0, 0.0, 0.0]

        #normalize
        for i in range (0,len(quat_prod)):
            quat_prod[i] /= norm

        #since negative and postive quats end up at the same orientation, pick which direction of rotation is shorter
        if quat_prod[3] < 0:
            for i in range (0, len(quat_prod)):
                quat_prod[i] = -quat_prod[i]

        #gets the half angle of the quat (cuz we multiply it again against the congate)
        half_sin = math.sqrt(quat_prod[0]**2 + quat_prod[1]**2 + quat_prod[2]**2)

        #avoid the floating point error by constraining the value
        safe_half_sin = 1.0 if (half_sin > 1.0) else (-1.0 if (half_sin < -1.0) else half_sin)

        #treat relally small numbers as 0
        if abs(safe_half_sin) < 1e-8:
            return [0.0, 0.0, 0.0]

        #convert to angle
        angle = 2.0 * math.atan2(safe_half_sin, quat_prod[3])

        #return the error in the form of quaternions
        return [angle * quat_prod[0] / half_sin, angle * quat_prod[1] / half_sin, angle * quat_prod[2] / half_sin]

    def __calculate_trans_force(self, target):
        error_pos = self.__calcluate_error_pos(target)

        distance = math.sqrt(sum(v*v for v in error_pos))

        if distance > 1e-6:
            desired_speed = min(
                self.max_linear_speed,
                math.sqrt(2.0 * self.braking_accel * distance)
            )

            desired_velocity = [
                v * desired_speed / distance for v in error_pos
            ]
        else:
            desired_velocity = [0.0, 0.0, 0.0]

        velocity_error = [
            desired_velocity[0] - self.current_velocity.x,
            desired_velocity[1] - self.current_velocity.y,
            desired_velocity[2] - self.current_velocity.z
        ]

        force = [
            self.velocity_gain * velocity_error[0],
            self.velocity_gain * velocity_error[1],
            self.velocity_gain * velocity_error[2]
        ]

        current_orientation = self.current_orientation

        applicable_force = self.__rotate_vector(
            [-current_orientation.x, -current_orientation.y,
            -current_orientation.z, current_orientation.w],
            force
        )

        return self.__clamp_vec(applicable_force, self.max_force)

    #possibly can be replaced to a simpler controller schem
    '''
    def __calculate_rot_torque(self, target):
        error_rot = self.__calculate_error_rot(target)
        w = self.current_angular_velocity
        torque = [self.p_term_rot * error_rot[0] - self.d_term_rot * w.x,
                  self.p_term_rot * error_rot[1] - self.d_term_rot * w.y,
                  self.p_term_rot * error_rot[2] - self.d_term_rot * w.z]
        return self.__clamp_vec(torque, self.max_torque)
    '''

    def __calculate_rot_torque(self, target):
        error_rot = self.__calculate_error_rot(target)

        angle = math.sqrt(sum(v*v for v in error_rot))
        w = self.current_angular_velocity

        angle_to_go = max(0.0, angle - self.rot_tolerance)

        if angle > 1e-6 and angle_to_go > 0.0:
            desired_speed = min(
                self.max_angular_speed,
                math.sqrt(2.0 * self.rot_braking_accel * angle_to_go)
            )

            desired_angular_velocity = [
                v * desired_speed / angle for v in error_rot
            ]
        else:
            desired_angular_velocity = [0.0, 0.0, 0.0]

        angular_velocity_error = [
            desired_angular_velocity[0] - w.x,
            desired_angular_velocity[1] - w.y,
            desired_angular_velocity[2] - w.z
        ]

        torque = [
            self.rot_velocity_gain * angular_velocity_error[0],
            self.rot_velocity_gain * angular_velocity_error[1],
            self.rot_velocity_gain * angular_velocity_error[2]
        ]

        return self.__clamp_vec(torque, self.max_torque)
        
    def __move_bot(self, target):
        force = self.__calculate_trans_force(target)
        torque = self.__calculate_rot_torque(target)

        self.__wrench_it(
            force[0], force[1], force[2],
            torque[0], torque[1], torque[2]
            #0.0, 0.0, 0.0
        )

        rospy.loginfo_throttle(
            1.0,
            'CP %d | V=%s | W=%s | FORCE_BODY=%s | TORQUE_BODY=%s',
            target['checkpoint_id'],
            [round(self.current_velocity.x, 3),
            round(self.current_velocity.y, 3),
            round(self.current_velocity.z, 3)],
            [round(self.current_angular_velocity.x, 3),
            round(self.current_angular_velocity.y, 3),
            round(self.current_angular_velocity.z, 3)],
            [round(f, 3) for f in force],
            [round(t, 3) for t in torque]
        )
            
    def __move_to_checkpoint_faster(self, target):
        rate = rospy.Rate(10)
        start = rospy.get_time()

        while not rospy.is_shutdown():

            #stop when asked to stop
            if self.stop_requested:
                rospy.logwarn('Movement stopped by stop request')
                return False

            #maybe causing problem, maybe not idk
            if self.current_position == None:
                rate.sleep()
                continue

            #fuck it        
            if rospy.get_time() - start > self.move_timeout:
                rospy.logwarn('move to %d timed out', target['checkpoint_id'])
                return False

            error_pos = self.__calcluate_error_pos(target)
            error_rot = self.__calculate_error_rot(target)

            #push along with the magnitudes of the vector, since wrnech require force not a vector
            error_pos_mag = math.sqrt(error_pos[0]**2 + error_pos[1]**2 + error_pos[2]**2)

            error_rot_mag = math.sqrt(error_rot[0]**2 + error_rot[1]**2 + error_rot[2]**2)

            velocity_n = math.sqrt(self.current_velocity.x**2 + self.current_velocity.y**2 + self.current_velocity.z**2)

            angular_velocity_n = math.sqrt(self.current_angular_velocity.x**2 + self.current_angular_velocity.y**2 + self.current_angular_velocity.z**2)

            if (error_pos_mag < self.pos_tolerance and error_rot_mag < self.rot_tolerance and velocity_n < self.velocity_tolerance and angular_velocity_n < self.angular_velocity_tolerance):
                return True

            #make sure to stop. idk if helps   
            #self.__wrench_it(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            self.__move_bot(target)

            o = self.current_orientation

            #for debuggin
            rospy.loginfo(
                'NAV p=%s q=%s | TARGET p=%s q=%s | POS ERR=%s | ROT ERR=%s',
                [self.current_position.x, self.current_position.y, self.current_position.z],
                [o.x, o.y, o.z, o.w],
                target['position'],
                target['quaternion'],
                self.__calcluate_error_pos(target),
                self.__calculate_error_rot(target)
            )

            rate.sleep()

        return False

    

#==========================================================================================

    def __run_user_flow(self, msg):
        try:
            self.mission_start_time = None
            self.passed_checkpoint_ids.clear()

            if not self.__notify_mission_start():
                rospy.logerr('Mission start notification failed')
                return

            # wait for valid navigation before planning the route
            nav_start = rospy.get_time()

            while self.current_position is None or self.last_nav_time is None:
                if rospy.get_time() - nav_start > 5.0:
                    rospy.logerr('Navigation data unavailable; aborting mission')
                    return

                if self.__mission_time_remaining() <= 0.0:
                    return

                rospy.sleep(0.05)

            route = self.__determine_route()

            if not route:
                rospy.logerr('Route generation failed')
                return

            rospy.loginfo('Expected checkpoints: %s',
                        sorted(self.expected_checkpoint_ids))

            for target in route:
                checkpoint_id = target['checkpoint_id']

                if self.__mission_time_remaining() <= 0.0:
                    rospy.logerr('Mission time expired before CP %d', checkpoint_id)
                    return

                # movement must succeed before checkpoint judgment
                if not self.__move_to_checkpoint_faster(target):
                    rospy.logerr('Movement to CP %d failed; aborting route',
                                checkpoint_id)
                    return

                # includes the one-second scoring qualification and judge action
                if not self.__notify_checkpoint_passed(target):
                    rospy.logerr('CP %d was not successfully passed; aborting route',
                                checkpoint_id)
                    return

                self.passed_checkpoint_ids.add(checkpoint_id)

                rospy.loginfo(
                    'Checkpoint progress: %d/%d',
                    len(self.passed_checkpoint_ids),
                    len(self.expected_checkpoint_ids)
                )

            missing = (
                self.expected_checkpoint_ids -
                self.passed_checkpoint_ids
            )

            if missing:
                rospy.logerr('Mission incomplete; unpassed checkpoints: %s',
                            sorted(missing))
                return

            if self.goalpoint_id not in self.passed_checkpoint_ids:
                rospy.logerr('GoalPoint %s has not been successfully passed',
                            self.goalpoint_id)
                return

            if self.__mission_time_remaining() <= 0.0:
                rospy.logerr('No time remaining for mission completion report')
                return

            # only report after every checkpoint, including the goal, has passed
            if not self.__notify_mission_finished():
                rospy.logerr('Mission completion report was rejected')
                return

            rospy.loginfo(
                'MISSION SUCCESS: all %d checkpoints passed; '
                'mission completion report accepted',
                len(self.passed_checkpoint_ids)
            )

        except Exception as exc:
            rospy.logerr('user flow failed: %s', exc)
 
    def __callback_start(self, msg):
        if self.__started:
            rospy.logwarn('start callback is already processed')
            return
        self.__started = True

        rospy.loginfo('start %s', msg)
        self.__run_user_flow(msg)

    def __stop_processing(self, request):
        try:
            #theres already a bit in the wrench_it function that prevents wrenching if values not zero
            #but oh well y not both
            with self.stop_lock:
                self.stop_requested = True
                command_active = self.__action_active
                checkpoint_active = self.__checkpoint_action_active

            if command_active:
                self.__command.cancel_goal()

            if checkpoint_active:
                self.__checkpoint_client.cancel_goal()

            self.__wrench_it(
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0
            )

            command_stopped = True
            checkpoint_stopped = True

            if command_active:
                command_stopped = self.__command.wait_for_result(
                    rospy.Duration(2.0)
                )

            if checkpoint_active:
                checkpoint_stopped = self.__checkpoint_client.wait_for_result(
                    rospy.Duration(2.0)
                )

            if not command_stopped or not checkpoint_stopped:
                rospy.logerr('Could not confirm cancellation of all active actions')
                return StopProcessingUserNodeResponse(
                    result=StopProcessingUserNodeResponse.ERROR
                )

            rospy.loginfo('stop confirmed; wrench output is neutral')

            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.SUCCESS
            )

        except Exception as exc:
            rospy.logerr('stop processing failed: %s', exc)
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.ERROR
            )
    
    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
