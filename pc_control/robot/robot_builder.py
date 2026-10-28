import math
from core.mesh import Mesh
from graphics.geometry import BoxGeometry, CylinderGeometry
from graphics.surfaceMaterial import SurfaceMaterial
from core.object3D import Object3D

def create_motor_joint(radius=0.2, thickness=0.8, color=[0.2, 0.2, 0.2]):
    """Khớp gập dạng chốt xuyên qua tay, trục pin nằm ngang theo X."""
    joint = Object3D()
    cylinder = Mesh(CylinderGeometry(radiusTop=radius, radiusBottom=radius, height=thickness),
                    SurfaceMaterial({"color": color}))
    cylinder.setRotationY(math.pi / 2)
    joint.add(cylinder)
    return joint

def create_capsule_link(length, width, thickness, color=[0.75, 0.75, 0.75]):
    link = Object3D()
    radius = width / 2.0

    box = Mesh(BoxGeometry(width=width, height=thickness, depth=length),
               SurfaceMaterial({"color": color}))
    box.setPosition([0, 0, length / 2])
    link.add(box)

    cyl_bottom = Mesh(CylinderGeometry(radiusTop=radius, radiusBottom=radius, height=thickness),
                      SurfaceMaterial({"color": color}))
    cyl_bottom.setPosition([0, 0, 0])
    link.add(cyl_bottom)

    cyl_top = Mesh(CylinderGeometry(radiusTop=radius, radiusBottom=radius, height=thickness),
                   SurfaceMaterial({"color": color}))
    cyl_top.setPosition([0, 0, length])
    link.add(cyl_top)

    return link

def build_robot_4dof(scene):
    ARM_WIDTH = 0.5
    ARM_THICK = 0.25
    PIN_RADIUS = 0.2 
    JOINT_THICK = 0.8 
    
    L1, L2, L3 = 1.2, 1.2, 1.0

    base = Object3D()
    scene.add(base)
    
    # =========================================================
    base_height = 0.4
    post_height = 0.77
    pedestal = Mesh(CylinderGeometry(radiusTop=0.8, radiusBottom=0.3, height=base_height),
                    SurfaceMaterial({"color": [0.4, 0.4, 0.4]}))
    pedestal.setRotationX(math.pi / 2) # Dựng đứng
    pedestal.setPosition([0, base_height / 2, 0])
    base.add(pedestal)

    # --- MOTOR 1: Khớp xoay đế ---
    motor1 = Object3D()
    motor1.setPosition([0, base_height, 0])

    motor1_disk = Mesh(CylinderGeometry(radiusTop=0.25, radiusBottom=0.3, height=0.1),
                    SurfaceMaterial({"color": [0.2, 0.2, 0.2]}))
    motor1_disk.setRotationX(math.pi / 2)
    motor1_disk.setPosition([0, 0.05, 0])
    motor1.add(motor1_disk)
    base.add(motor1)

    vertical_post = Mesh(BoxGeometry(width=0.4, height=post_height, depth=ARM_THICK), 
                         SurfaceMaterial({"color": [0.25, 0.25, 0.25]}))
    vertical_post.setPosition([0, 0.1 + post_height / 2, 0])
    motor1.add(vertical_post)

    # --- MOTOR 2: Khớp vai ---
    motor2 = create_motor_joint(radius=PIN_RADIUS, thickness=JOINT_THICK)
    motor2.setPosition([0, 0.1 + post_height, 0])
    motor1.add(motor2)

    link1 = create_capsule_link(length=L1, width=ARM_WIDTH, thickness=ARM_THICK)
    motor2.add(link1)

    # --- MOTOR 3: Khớp khuỷu tay ---
    motor3 = create_motor_joint(radius=PIN_RADIUS, thickness=JOINT_THICK)
    motor3.setPosition([0, 0, L1])
    motor2.add(motor3)

    link2 = create_capsule_link(length=L2, width=ARM_WIDTH, thickness=ARM_THICK)
    motor3.add(link2)

    # --- MOTOR 4: Khớp cổ tay ---
    motor4 = create_motor_joint(radius=PIN_RADIUS * 0.8, thickness=JOINT_THICK)
    motor4.setPosition([0, 0, L2])
    motor3.add(motor4)

    # --- ĐẦU HÚT ---
    end_effector = Object3D()
    ee_box = Mesh(BoxGeometry(width=0.2, height=0.2, depth=L3),
                  SurfaceMaterial({"color": [0.15, 0.15, 0.15]}))
    ee_box.setPosition([0, 0, L3 / 2])
    end_effector.add(ee_box)

    ee_cup = Mesh(CylinderGeometry(radiusTop=0.15, radiusBottom=0.05, height=0.1),
                  SurfaceMaterial({"color": [0.8, 0.1, 0.1]}))
    ee_cup.setPosition([0, 0, L3 + 0.05])
    end_effector.add(ee_cup)

    motor4.add(end_effector)

    return {
        "motor1": motor1,
        "motor2": motor2,
        "motor3": motor3,
        "motor4": motor4,
    }

def apply_joint_rotations(joints, angles):
    # Dùng trực tiếp giá trị angles truyền vào
    joints["motor1"].setRotationY(angles[0])
    joints["motor2"].setRotationX(-angles[1])
    joints["motor3"].setRotationX(-angles[2])
    joints["motor4"].setRotationX(-angles[3])
