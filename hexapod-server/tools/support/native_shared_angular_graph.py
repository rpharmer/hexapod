"""E31 necessary force/lever/camera constraints for the offline E16 graph.

One Cayley error per actual quaternion acquisition, not per term or across
independent acquisitions. All old constraints remain. Depth/velocity and
depth/gyro moments use integrated McCormick inequalities: no constant-depth,
midpoint-motion or sample-independence approximation is made.
"""
from fractions import Fraction as F

from support import native_small_angle_lift as l


def scale_variable(p, variable, factor):
    factor = F(factor)
    values = [factor*F(x) for x in p.bounds[variable]]
    result = p.variable(l.rounded_box(min(values), max(values)))
    p.row({result: 1, variable: -factor}, (0, 0))
    return result


def sum_variables(p, variables):
    lo = sum((F(p.bounds[k][0]) for k in variables), F(0))
    hi = sum((F(p.bounds[k][1]) for k in variables), F(0))
    result = p.variable(l.rounded_box(lo, hi))
    row = {result: F(1)}
    for k in variables:
        l.add_term(row, k, -1)
    p.row(row, (0, 0))
    return result


def source_index(packets):
    result = {}
    for row in packets[1:]:
        if row["role"] != "imu_quaternion":
            continue
        key = row["sequence"]
        l.require(key not in result and row["acquired_us"] == row["earliest_end_us"] == row["latest_end_us"], "duplicate/uncertain original attitude")
        result[key] = row
    return result


class AngularHook:
    def __init__(self, frame, context, attitudes, model, force_observations, force_cap, clone_terms=False, camera=True, linked_gyro=False, registry=None, moments=None):
        self.frame, self.context, self.attitudes, self.model = frame, context, attitudes, model
        self.force, self.force_cap = force_observations, F(force_cap)
        self.clone_terms, self.camera = clone_terms, camera
        self.linked_gyro = linked_gyro
        self.registry = registry
        self.moments = moments
        self.diagnostics = {}

    def __call__(self, p, state):
        model, frame = self.model, self.frame
        l.require(model["body_from_imu_wxyz"] == [1, 0, 0, 0], "nonidentity nominal IMU mount unsupported by this lift; no fallback")
        angle = F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"])
        registry = self.registry or l.AttitudeVariables(p, angle, self.clone_terms)
        l.require(registry.program is p and registry.bound == l.radius(angle) and
                  registry.clone_terms == self.clone_terms, "incompatible shared angle registry")
        beta, cache = registry.bound, {}
        moments = self.moments
        if moments is not None:
            moments.begin(p, self.context, frame, dict(model, declared_force_cap_mps2=self.force_cap))

        def product(left, right):
            return moments.product(left, right) if moments is not None else l.product(p, left, right, cache)

        def scaled(variable, factor):
            return moments.scale(variable, factor) if moments is not None else scale_variable(p, variable, factor)

        def summed(variables):
            return moments.sum(variables) if moments is not None else sum_variables(p, variables)
        rate, mount = F(model["attitude_rate_radps"]), F(model["imu_mount_angle_error_rad"])
        camera_mount = F(model["camera_mount_angle_error_rad"])
        imu_origin, camera_origin = l.vector(model["imu_origin_body_m"]), l.vector(model["camera_origin_body_m"])
        imu_origin_norm = l.norm_upper([(v, v) for v in imu_origin])
        camera_origin_norm = l.norm_upper([(v, v) for v in camera_origin])
        camera_matrix = l.rotation(model["body_from_camera_wxyz"])
        camera_axes = [l.matvec(camera_matrix, tuple(F(k == axis) for k in range(3))) for axis in range(2)]
        beam = l.matvec(camera_matrix, (F(0), F(0), F(1)))
        before_variables, before_rows = len(p.bounds), len(p.rows)

        def anchor(source, term):
            original = self.attitudes.get(source["sequence"])
            l.require(original is not None and original["earliest_end_us"] == source["earliest_end_us"] and
                      original["latest_end_us"] == source["latest_end_us"], "graph attitude missing from original packets")
            q = original["values"][:4]
            return l.rotation(q), registry.get(source, self.context, q, term)

        def linear_rotation(row, matrix, c, value, output, sign=1):
            constant, coefficient = l.rotated_vector(matrix, value)
            for j in range(3):
                l.add_term(row, c[j], sign*coefficient[output][j])
            return sign*constant[output]

        # The force observation and lever at the SAME acquisition use the
        # SAME error c; gyro/node and flow errors elsewhere remain independent.
        node_at = {node["time_us"]: k for k, node in enumerate(frame["nodes"])}
        for observation in self.force:
            start, end = observation["start_us"], observation["end_us"]
            l.require(start in node_at and end in node_at, "force endpoints absent from graph")
            k, j = node_at[start], node_at[end]
            source = frame["nodes"][k]["attitude_source"]
            l.require(source["earliest_end_us"] == start, "force anchor is not the actual endpoint observation")
            matrix, c = anchor(source, "force")
            dt = F(end-start, 1000000)
            corrected = tuple(F(v)-F(b)*dt for v, b in zip(observation["sensor_axis_integral_mps"], model["accelerometer_bias_sensor"]))
            error = F(1e-7)+F(model["bias_norm_error_mps2"])*dt
            norm = l.norm_upper([(v, v) for v in corrected])
            remainder = error+beta*beta*norm/2+self.force_cap*rate*dt*dt/2
            for axis in range(2):
                row = {state["IMU"][j][axis]: F(1), state["IMU"][k][axis]: F(-1)}
                constant = linear_rotation(row, matrix, c, corrected, axis, -1)
                # Planar gravity is exactly zero in the declared local frame.
                p.row(row, l.rounded_box(-constant-remainder, -constant+remainder))

        for k, node in enumerate(frame["nodes"]):
            source = node["attitude_source"]
            matrix, c = anchor(source, "lever")
            gyro = state["gyro"][k]
            gyro_norm = l.norm_upper([p.bounds[v] for v in gyro])
            lever_norm = gyro_norm*imu_origin_norm
            gap = F(abs(node["time_us"]-source["earliest_end_us"]), 1000000)
            remainder = (beta*beta/2+rate*gap+mount)*lever_norm+gyro_norm*F(model["imu_origin_error_m"])
            products = [[product(c[a], gyro[b]) for b in range(3)] for a in range(3)]
            for axis in range(2):
                row = {state["lever"][k][axis]: F(1)}
                for b in range(3):
                    basis = tuple(F(j == b) for j in range(3))
                    value = l.cross(basis, imu_origin)
                    base, coefficient = l.rotated_vector(matrix, value)
                    l.add_term(row, gyro[b], -base[axis])
                    for a in range(3):
                        l.add_term(row, products[a][b], -coefficient[axis][a])
                p.row(row, l.rounded_box(-remainder, remainder))

        inverse_depths, camera_groups = [], {}
        if self.camera:
            for k, edge in enumerate(frame["edges"]):
                source = edge["attitude_source"]
                matrix, c = anchor(source, "camera")
                start, end = frame["nodes"][k]["time_us"], frame["nodes"][k+1]["time_us"]
                dt = F(end-start, 1000000)
                gap = F(max(abs(start-source["earliest_end_us"]), abs(end-source["earliest_end_us"])), 1000000)
                # Recover an OUTER scalar inverse-depth range from old A
                # and a full-angle unit-axis enclosure. No fitted true depth.
                axis_error = angle+mount+camera_mount+rate*gap
                lower, upper = F(0), None
                for i, axis in enumerate(camera_axes):
                    nominal = l.matvec(matrix, axis)
                    for j in range(2):
                        denominator = (nominal[j]-axis_error, nominal[j]+axis_error)
                        if denominator[0] <= 0 <= denominator[1]:
                            continue
                        ends = [F(a)/b for a in edge["A"][2*i+j] for b in denominator]
                        lower = max(lower, min(ends))
                        upper = max(ends) if upper is None else min(upper, max(ends))
                l.require(upper is not None and 0 <= lower <= upper and upper > 0, "no finite positive-depth enclosure; no fallback")
                s_bounds = l.rounded_box(lower, upper)
                inverse_depths.append(s_bounds)
                integral_s = (moments.scalar(("inverse_depth_integral", start, end), l.rounded_box(lower*dt, upper*dt))
                              if moments is not None else p.variable(l.rounded_box(lower*dt, upper*dt)))
                relative, absolute = [], []
                point = state["body_point"][k]
                velocity_bounds = []
                for axis in range(2):
                    rel = (moments.integrated_product(("relative_body", frame["sequence"], start, end, axis),
                                                     state["body_integral"][k][axis], integral_s, point[axis], s_bounds, dt)
                           if moments is not None else l.integrated_product(p, state["body_integral"][k][axis], integral_s, point[axis], s_bounds, dt))
                    endpoint = product(state["endpoint"][axis], integral_s)
                    relative.append(rel)
                    absolute.append(summed([rel, endpoint]))
                    velocity_bounds.append((F(point[axis][0])+F(p.bounds[state["endpoint"][axis]][0]),
                                            F(point[axis][1])+F(p.bounds[state["endpoint"][axis]][1])))
                weighted_gyro = []
                for axis in range(3):
                    iw = scaled(state["gyro_mean"][k][axis], dt)
                    weighted_gyro.append(moments.integrated_product(("weighted_gyro", frame["sequence"], start, end, axis),
                                                                    iw, integral_s, edge["gyro"][axis], s_bounds, dt)
                                         if moments is not None else l.integrated_product(p, iw, integral_s, edge["gyro"][axis], s_bounds, dt))
                key = (source["sequence"], source["earliest_end_us"])
                group = camera_groups.setdefault(key, {"matrix": matrix, "c": c, "relative": [[], []], "absolute": [[], []],
                                                        "weighted_gyro": [[], [], []], "gyro_integral": [[], [], []],
                                                        "rate_error": [F(0), F(0)], "motion_error": [F(0), F(0)], "nongyro": [(F(0), F(0)), (F(0), F(0))]})
                absolute_norm = l.norm_upper(velocity_bounds)
                relative_norm = l.norm_upper(point)
                gyro_norm = l.norm_upper(edge["gyro"])
                angular_remainder = beta*beta/2+mount+camera_mount+rate*gap
                for axis in range(2):
                    group["relative"][axis].append(relative[axis])
                    group["absolute"][axis].append(absolute[axis])
                    group["motion_error"][axis] += angular_remainder*relative_norm*upper*dt
                    group["rate_error"][axis] += angular_remainder*absolute_norm*upper*dt
                    group["rate_error"][axis] += gyro_norm*(camera_mount*camera_origin_norm+F(model["camera_origin_error_m"]))*upper*dt
                    group["rate_error"][axis] += 2*camera_mount*gyro_norm*dt
                    lo, hi = edge["nongyro_offset"][axis]
                    group["nongyro"][axis] = (group["nongyro"][axis][0]+F(lo)*dt, group["nongyro"][axis][1]+F(hi)*dt)
                for axis in range(3):
                    group["weighted_gyro"][axis].append(weighted_gyro[axis])
                    group["gyro_integral"][axis].append(scaled(state["gyro_mean"][k][axis], dt))

            motion_rows, angle_rows = [{}, {}], [{}, {}]
            motion_errors, rate_errors = [F(0), F(0)], [(F(0), F(0)), (F(0), F(0))]
            for group in camera_groups.values():
                relative = [summed(row) for row in group["relative"]]
                absolute = [summed(row) for row in group["absolute"]]
                weighted_gyro = [summed(row) for row in group["weighted_gyro"]]
                gyro_integral = [summed(row) for row in group["gyro_integral"]]
                for axis, camera_axis in enumerate(camera_axes):
                    constant, coefficient = l.rotated_vector(group["matrix"], camera_axis)
                    for j in range(2):
                        l.add_term(motion_rows[axis], relative[j], constant[j])
                        l.add_term(angle_rows[axis], absolute[j], constant[j])
                        for a in range(3):
                            l.add_term(motion_rows[axis], product(group["c"][a], relative[j]), coefficient[j][a])
                            l.add_term(angle_rows[axis], product(group["c"][a], absolute[j]), coefficient[j][a])
                    lever, spin = l.cross(camera_origin, camera_axis), l.cross(beam, camera_axis)
                    for j in range(3):
                        l.add_term(angle_rows[axis], weighted_gyro[j], lever[j])
                        l.add_term(angle_rows[axis], gyro_integral[j], spin[j])
                    motion_errors[axis] += group["motion_error"][axis]
                    lo, hi = group["nongyro"][axis]
                    radius = group["rate_error"][axis]
                    rate_errors[axis] = (rate_errors[axis][0]+lo-radius, rate_errors[axis][1]+hi+radius)
            for axis in range(2):
                lo, hi = map(F, frame["motion"][axis])
                p.row(motion_rows[axis], l.rounded_box(-hi-motion_errors[axis], -lo+motion_errors[axis]))
                lo, hi = map(F, frame["angle"][axis])
                p.row(angle_rows[axis], l.rounded_box(lo-rate_errors[axis][1], hi-rate_errors[axis][0]))

        gyro_relations = []
        if self.linked_gyro:
            from support import native_linked_gyro_graph
            gyro_relations = native_linked_gyro_graph.constrain(p, state, frame, self.context, self.attitudes, model, registry)
        self.diagnostics.update(added_variables=len(p.bounds)-before_variables, added_rows=len(p.rows)-before_rows,
                                distinct_attitude_acquisitions=len(registry.identities), angle_variable_families=len(registry.variables),
                                cloned_between_terms=self.clone_terms, camera_groups=len(camera_groups),
                                inverse_depth_ranges=[list(row) for row in inverse_depths],
                                gyro_endpoint_relations=gyro_relations,
                                within_exposure_depth_velocity_covariance_retained=True)
        if moments is not None:
            self.diagnostics["common_physical_moments"] = moments.statistics()
