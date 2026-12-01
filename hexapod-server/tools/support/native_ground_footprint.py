"""Exact ground-footprint identity for future retained-history outer bounds.

C is camera centre, A local-from-camera, d=A*ez, L=-Cz/dz>0.
G=C+L*d lies on the ground. For the native image-rate convention f,
Gdot_xy=L*(A_xy,xy-d_xy*A_z,xy/dz)*f. The same attitude/depth appear
everywhere; no product of means is introduced. This module supplies an
identity only, not sensor-error, integration or qualification bounds.
"""


def add(a,b):return [x+y for x,y in zip(a,b)]
def scale(a,k):return [k*x for x in a]
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def cross(a,b):return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
def mv(a,v):return [dot(row,v) for row in a]
def transpose(a):return list(map(list,zip(*a)))
def mm(a,b):return [[dot(row,col) for col in zip(*b)] for row in a]


def footprint(position,local_from_body,camera_origin,body_from_camera):
    centre = add(position,mv(local_from_body,camera_origin))
    matrix = mm(local_from_body,body_from_camera);ray = [row[2] for row in matrix]
    if not centre[2] > 0 or not ray[2] < 0:raise ValueError("positive downward ground intersection required")
    depth = -centre[2]/ray[2]
    return add(centre,scale(ray,depth)),depth,matrix


def rate_matrix(matrix,depth):
    if not depth > 0 or not matrix[2][2] < 0:raise ValueError("positive depth/downward camera required")
    return [[depth*(matrix[r][a]-matrix[r][2]*matrix[2][a]/matrix[2][2]) for a in range(2)] for r in range(2)]


def image_rate(local_camera_velocity,body_omega,body_from_camera,matrix,depth):
    velocity = mv(transpose(matrix),local_camera_velocity)
    omega = mv(transpose(body_from_camera),body_omega)
    return [velocity[0]/depth+omega[1],velocity[1]/depth-omega[0]]


def current_velocity_closure(ground_displacement,offset_displacement,weighted_specific_force_integral,
                             gravity,span,end_imu_lever_velocity):
    """Component form after integration by parts, no integral approximation.

offset=R*(camera_origin-imu_origin)+depth*d. weighted_specific_force_integral
is integral (t-start)*R(t)*specific_force(t) dt, NOT a product of means.
Only horizontal components are returned; ground displacement has z=0.
"""
    if not span > 0:raise ValueError("positive retained span required")
    return [(ground_displacement[a]-offset_displacement[a]+weighted_specific_force_integral[a])/span+
            gravity[a]*span/2-end_imu_lever_velocity[a] for a in range(2)]
