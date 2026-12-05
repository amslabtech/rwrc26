"""Per-node planner parameters, independent of ROS.

placenav.yaml node_params: {map name: [section, ...]}. Each section names a node
range and the parameters to use there, grouped by dynamic_reconfigure server
(relative to the bridge node, e.g. TebLocalPlannerROS or local_costmap/inflation):

    node_params:
      whill_full_route_adaptive_c2_tsukuba_3.5:
        - nodes: [115, 119]
          TebLocalPlannerROS: {inflation_dist: 0.4, weight_inflation: 1.0}

From node a to node b (a < subgoal <= b, after the robot reached node a and
before it reaches node b; the same rule as the crosswalk sections) the listed
parameters take these values. Outside every section, each parameter that some
section changes is set back to the value it had when the node started (the
bridge config).
"""


def parse_sections(sections):
    """[{nodes: [a, b], <server>: {name: value}}, ...] -> [((a, b), {server: {name: value}}), ...].

    Sections must be ordered and disjoint with a < b; values must be numbers or booleans.
    """
    parsed, previous = [], 0
    for section in sections or []:
        if not isinstance(section, dict) or 'nodes' not in section:
            raise ValueError('node_params sections must be {nodes: [a, b], <server>: {name: value}}: %r' % (section,))
        nodes = section['nodes']
        if (not isinstance(nodes, (list, tuple)) or len(nodes) != 2 or
                not all(type(n) is int for n in nodes)):
            raise ValueError('node_params nodes must be [start node, end node] integers: %r' % (nodes,))
        a, b = nodes
        if not previous <= a < b:
            raise ValueError('node_params sections must be ordered and disjoint with start < end: %r' % (nodes,))
        servers = {}
        for server, values in section.items():
            if server == 'nodes':
                continue
            if not isinstance(values, dict) or not values:
                raise ValueError('node_params %s must map parameter names to values: %r' % (server, values))
            for name, value in values.items():
                if not isinstance(value, (bool, int, float)):
                    raise ValueError('node_params %s/%s must be a number or a boolean: %r' % (server, name, value))
            servers[str(server).strip('/')] = dict(values)
        if not servers:
            raise ValueError('node_params section %r sets no parameters' % (nodes,))
        parsed.append(((a, b), servers))
        previous = b
    return parsed


def section_index(sections, subgoal):
    """Index of the section the robot is driving through (a < subgoal <= b), None outside every section."""
    if subgoal is None:
        return None
    for i, ((a, b), _) in enumerate(sections):
        if a < subgoal <= b:
            return i
    return None


def changed_parameters(sections):
    """{server: {names}} of every parameter some section sets."""
    names = {}
    for _, servers in sections:
        for server, values in servers.items():
            names.setdefault(server, set()).update(values)
    return names


def target_values(sections, index, baseline):
    """{server: {name: value}} to apply in section `index` (None: outside), from the baseline values."""
    target = {server: dict(values) for server, values in baseline.items()}
    if index is not None:
        for server, values in sections[index][1].items():
            target.setdefault(server, {}).update(values)
    return target
