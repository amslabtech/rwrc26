#!/usr/bin/env python3
"""Switch planner parameters by node section (placenav.yaml node_params).

In each section of ~sections_param[~map_name] (or ~sections), from node a to node b
(a < subgoal <= b), the listed parameters of the bridge's dynamic_reconfigure servers
(~bridge_ns/<server>, e.g. TebLocalPlannerROS: inflation_dist, weight_inflation) take the
section's values; outside every section they return to the values the servers had when
this node connected (the bridge config). The subgoal number comes from
/toponav/localization_diagnostics. dynamic_reconfigure also writes the values to the
parameter server, so the bridge's own reads of TebLocalPlannerROS/* follow.
"""
from pathlib import Path
import sys
import threading

import dynamic_reconfigure.client
import rospy
from std_msgs.msg import String


class NodeParamsNode:
    def __init__(self):
        sys.path.insert(0, str(Path(rospy.get_param('~placenav_src', '/home/user/ws/src/PlaceNav/src'))))
        from placenav import node_params as np_
        self.np = np_
        self.sections = np_.parse_sections(self.load_sections())
        self.bridge_ns = rospy.get_param('~bridge_ns', '/placenav_teb_bridge').rstrip('/')
        self.lock = threading.Lock()
        self.subgoal = None
        self.clients = {}
        self.baseline = {}
        self.applied = {}       # {server: {name: value}} last written
        self.applied_index = 'unset'
        self.status_pub = rospy.Publisher('~status', String, queue_size=1, latch=True)
        if not self.sections:
            rospy.loginfo('Node params: no sections for map %s', rospy.get_param('~map_name', ''))
            self.status_pub.publish(String(data='no sections'))
            return
        rospy.loginfo('Node params: %s', '; '.join(
            '%d-%d %s' % (a, b, servers) for (a, b), servers in self.sections))
        from placenav_viz_msgs.msg import LocalizationDiagnostics
        rospy.Subscriber(rospy.get_param('~localization_topic', '/toponav/localization_diagnostics'),
                         LocalizationDiagnostics, self.on_localization, queue_size=1)
        threading.Thread(target=self.run, daemon=True).start()

    def load_sections(self):
        if rospy.has_param('~sections'):
            return rospy.get_param('~sections')
        table = rospy.get_param(rospy.get_param('~sections_param', '/placenav_runner/node_params'), {}) or {}
        if not isinstance(table, dict):
            raise ValueError('node_params must map map names to sections')
        return table.get(str(rospy.get_param('~map_name', '')), [])

    def on_localization(self, message):
        with self.lock:
            self.subgoal = int(message.subgoal_idx)

    # ------------------------------------------------------------ servers
    def connect(self):
        """Wait for every server, read its current values as the baseline. Unknown names are dropped."""
        for server, names in self.np.changed_parameters(self.sections).items():
            name = '%s/%s' % (self.bridge_ns, server)
            client = None
            while client is None and not rospy.is_shutdown():
                try:
                    client = dynamic_reconfigure.client.Client(name, timeout=2.0)
                except rospy.ROSException:
                    rospy.logwarn_throttle(10.0, 'Node params: waiting for %s', name)
            if rospy.is_shutdown():
                return False
            config = client.get_configuration(timeout=5.0) or {}
            unknown = sorted(n for n in names if n not in config)
            if unknown:
                rospy.logerr('Node params: %s has no %s; ignored', name, ', '.join(unknown))
            self.clients[server] = client
            self.baseline[server] = {n: config[n] for n in names if n in config}
            rospy.loginfo('Node params: %s defaults %s', name, self.baseline[server])
        # Drop unknown names from the sections and match the servers' types (int vs double).
        for _, servers in self.sections:
            for server, values in servers.items():
                base = self.baseline.get(server, {})
                for n in list(values):
                    if n not in base:
                        del values[n]
                    elif isinstance(base[n], bool):
                        values[n] = bool(values[n])
                    elif isinstance(base[n], int):
                        values[n] = int(round(values[n]))
                    else:
                        values[n] = float(values[n])
        self.applied = {server: dict(values) for server, values in self.baseline.items()}
        return True

    def apply(self, index):
        target = self.np.target_values(self.sections, index, self.baseline)
        ok = True
        for server, values in target.items():
            changes = {n: v for n, v in values.items() if self.applied.get(server, {}).get(n) != v}
            if not changes:
                continue
            try:
                self.clients[server].update_configuration(changes)
                self.applied[server].update(changes)
                rospy.loginfo('Node params: %s/%s %s', self.bridge_ns, server, changes)
            except (rospy.ServiceException, rospy.ROSException) as error:
                rospy.logwarn('Node params: %s/%s update failed (%s); retrying', self.bridge_ns, server, error)
                ok = False
        return ok

    def run(self):
        if not self.connect():
            return
        rate = rospy.Rate(float(rospy.get_param('~rate', 5.0)))
        while not rospy.is_shutdown():
            with self.lock:
                subgoal = self.subgoal
            index = self.np.section_index(self.sections, subgoal)
            if index != self.applied_index and self.apply(index):
                self.applied_index = index
                if index is None:
                    text = 'default at subgoal %s' % subgoal
                else:
                    (a, b), _ = self.sections[index]
                    text = 'section %d-%d at subgoal %s' % (a, b, subgoal)
                rospy.loginfo('Node params: %s', text)
                self.status_pub.publish(String(data=text))
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                return


if __name__ == '__main__':
    rospy.init_node('node_params')
    NodeParamsNode()
    rospy.spin()
