import xml.etree.ElementTree as xml_et
import numpy as np
from PIL import Image

INPUT_SCENE_PATH = "./scene.xml"
OUTPUT_SCENE_PATH = "../scene_terrain_large.xml"

# zyx euler angle to quaternion
def euler_to_quat(roll, pitch, yaw):
    cx = np.cos(roll / 2)
    sx = np.sin(roll / 2)
    cy = np.cos(pitch / 2)
    sy = np.sin(pitch / 2)
    cz = np.cos(yaw / 2)
    sz = np.sin(yaw / 2)
    return np.array([
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz,
    ], dtype=np.float64)

def euler_to_rot(roll, pitch, yaw):
    rot_x = np.array([[1,0,0],[0,np.cos(roll),-np.sin(roll)],[0,np.sin(roll),np.cos(roll)]], dtype=np.float64)
    rot_y = np.array([[np.cos(pitch),0,np.sin(pitch)],[0,1,0],[-np.sin(pitch),0,np.cos(pitch)]], dtype=np.float64)
    rot_z = np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]], dtype=np.float64)
    return rot_z @ rot_y @ rot_x

def rot2d(x, y, yaw):
    nx = x * np.cos(yaw) - y * np.sin(yaw)
    ny = x * np.sin(yaw) + y * np.cos(yaw)
    return nx, ny

def rot3d(pos, euler):
    R = euler_to_rot(euler[0], euler[1], euler[2])
    return R @ pos

def list_to_str(vec):
    return " ".join(str(s) for s in vec)

class TerrainGenerator:
    def __init__(self) -> None:
        self.scene = xml_et.parse(INPUT_SCENE_PATH)
        self.root = self.scene.getroot()
        self.worldbody = self.root.find("worldbody")
        self.asset = self.root.find("asset")

    def AddBox(self, position=[1.0,0.0,0.0], euler=[0.0,0.0,0.0], size=[0.1,0.1,0.1]):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(position)
        geo.attrib["type"] = "box"
        geo.attrib["size"] = list_to_str(0.5 * np.array(size))
        geo.attrib["quat"] = list_to_str(euler_to_quat(euler[0], euler[1], euler[2]))
        geo.attrib["rgba"] = "0.5 0.45 0.4 1"

    def AddGeometry(self, position=[1.0,0.0,0.0], euler=[0.0,0.0,0.0], size=[0.1,0.1], geo_type="box"):
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["pos"] = list_to_str(position)
        geo.attrib["type"] = geo_type
        geo.attrib["size"] = list_to_str(0.5 * np.array(size))
        geo.attrib["quat"] = list_to_str(euler_to_quat(euler[0], euler[1], euler[2]))
        geo.attrib["rgba"] = "0.55 0.5 0.45 1"

    def AddStairs(self, init_pos=[1.0,0.0,0.0], yaw=0.0, width=0.2, height=0.15, length=1.5, stair_nums=10):
        local_pos = [0.0, 0.0, -0.5 * height]
        for i in range(stair_nums):
            local_pos[0] += width
            local_pos[2] += height
            x, y = rot2d(local_pos[0], local_pos[1], yaw)
            self.AddBox([x + init_pos[0], y + init_pos[1], local_pos[2]], [0.0, 0.0, yaw], [width, length, height])

    def AddSuspendStairs(self, init_pos=[1.0,0.0,0.0], yaw=1.0, width=0.2, height=0.15, length=1.5, gap=0.1, stair_nums=10):
        local_pos = [0.0, 0.0, -0.5 * height]
        for i in range(stair_nums):
            local_pos[0] += width
            local_pos[2] += height
            x, y = rot2d(local_pos[0], local_pos[1], yaw)
            self.AddBox([x + init_pos[0], y + init_pos[1], local_pos[2]], [0.0, 0.0, yaw], [width, length, abs(height - gap)])

    def AddRoughGround(self, init_pos=[1.0,0.0,0.0], euler=[0.0,-0.0,0.0], nums=[10,10],
                       box_size=[0.5,0.5,0.5], box_euler=[0.0,0.0,0.0], separation=[0.2,0.2],
                       box_size_rand=[0.05,0.05,0.05], box_euler_rand=[0.2,0.2,0.2], separation_rand=[0.05,0.05]):
        local_pos = [0.0, 0.0, -0.5 * box_size[2]]
        new_separation = np.array(separation) + np.array(separation_rand) * np.random.uniform(-1.0, 1.0, 2)
        for i in range(nums[0]):
            local_pos[0] += new_separation[0]
            local_pos[1] = 0.0
            for j in range(nums[1]):
                new_box_size = np.array(box_size) + np.array(box_size_rand) * np.random.uniform(-1.0, 1.0, 3)
                new_box_euler = np.array(box_euler) + np.array(box_euler_rand) * np.random.uniform(-1.0, 1.0, 3)
                new_separation = np.array(separation) + np.array(separation_rand) * np.random.uniform(-1.0, 1.0, 2)
                local_pos[1] += new_separation[1]
                pos = rot3d(local_pos, euler) + np.array(init_pos)
                self.AddBox(pos, new_box_euler, new_box_size)

    def AddPerlinHeighField(self, position=[1.0,0.0,0.0], euler=[0.0,-0.0,0.0], size=[1.0,1.0],
                            height_scale=0.2, negative_height=0.2, image_width=128, img_height=128,
                            smooth=100.0, perlin_octaves=6, perlin_persistence=0.5, perlin_lacunarity=2.0,
                            output_hfield_image="height_field.png"):
        from noise import pnoise2
        terrain_image = np.zeros((img_height, image_width), dtype=np.uint8)
        for y in range(image_width):
            for x in range(image_width):
                noise_value = pnoise2(x / smooth, y / smooth, octaves=perlin_octaves,
                                      persistence=perlin_persistence, lacunarity=perlin_lacunarity)
                terrain_image[y, x] = int((noise_value + 1) / 2 * 255)
        Image.fromarray(terrain_image, mode='L').save("../" + output_hfield_image)
        hfield = xml_et.SubElement(self.asset, "hfield")
        hfield.attrib["name"] = output_hfield_image.replace(".png", "")
        hfield.attrib["size"] = list_to_str([size[0] / 2.0, size[1] / 2.0, height_scale, negative_height])
        hfield.attrib["file"] = "../" + output_hfield_image
        geo = xml_et.SubElement(self.worldbody, "geom")
        geo.attrib["type"] = "hfield"
        geo.attrib["hfield"] = output_hfield_image.replace(".png", "")
        geo.attrib["pos"] = list_to_str(position)
        geo.attrib["quat"] = list_to_str(euler_to_quat(euler[0], euler[1], euler[2]))

    def Save(self):
        self.scene.write(OUTPUT_SCENE_PATH)

if __name__ == "__main__":
    np.random.seed(42)
    tg = TerrainGenerator()

    # 1. 大型 Box 障碍群
    tg.AddBox(position=[3.0, 0.0, 0.3], euler=[0,0,0.3], size=[2.0, 1.0, 0.6])
    tg.AddBox(position=[4.5, 1.5, 0.2], euler=[0,0,-0.2], size=[1.5, 2.0, 0.4])
    tg.AddBox(position=[5.5, -1.0, 0.25], euler=[0,0,0.5], size=[1.0, 1.5, 0.5])
    tg.AddBox(position=[6.5, 0.5, 0.15], euler=[0,0,-0.4], size=[1.2, 0.8, 0.3])

    # 2. 圆柱障碍群
    tg.AddGeometry(position=[3.5, 2.0, 0.2], euler=[0,0,0], size=[0.4, 0.4, 0.4], geo_type="sphere")
    tg.AddGeometry(position=[4.0, -2.0, 0.15], euler=[0,0,0], size=[0.3, 0.3, 0.3], geo_type="sphere")
    tg.AddGeometry(position=[5.0, 2.5, 0.25], euler=[0,0,0], size=[0.5, 0.5], geo_type="cylinder")
    tg.AddGeometry(position=[6.0, -2.5, 0.2], euler=[0,0,0], size=[0.4, 0.4], geo_type="cylinder")

    # 3. 超长楼梯 (A)
    tg.AddStairs(init_pos=[2.0, 4.0, 0.0], yaw=0.0, width=0.25, height=0.12, length=2.0, stair_nums=15)

    # 4. 悬空楼梯 (B)
    tg.AddSuspendStairs(init_pos=[2.0, 7.0, 0.0], yaw=0.0, width=0.25, height=0.12, length=2.0, gap=0.08, stair_nums=15)

    # 5. 大型斜坡
    tg.AddBox(position=[-2.0, 3.0, 0.4], euler=[0.0, -0.6, 0.3], size=[4.0, 2.0, 0.1])
    tg.AddBox(position=[-3.5, 0.0, 0.5], euler=[0.0, 0.5, -0.2], size=[3.0, 1.5, 0.1])

    # 6. 粗糙地面 (大片随机石块)
    tg.AddRoughGround(init_pos=[-4.0, -3.0, 0.0], euler=[0,0,0.0], nums=[15, 12],
                      box_size=[0.6, 0.6, 0.4], box_euler=[0.0,0.0,0.0],
                      separation=[0.3, 0.3], box_size_rand=[0.1,0.1,0.1],
                      box_euler_rand=[0.3,0.3,0.3], separation_rand=[0.1,0.1])

    tg.AddRoughGround(init_pos=[6.0, -4.0, 0.0], euler=[0,0,0.5], nums=[12, 10],
                      box_size=[0.5, 0.5, 0.35], box_euler=[0.0,0.0,0.0],
                      separation=[0.25, 0.25], box_size_rand=[0.08,0.08,0.08],
                      box_euler_rand=[0.2,0.2,0.2], separation_rand=[0.08,0.08])

    # 7. 超大型 Perlin 高度场
    tg.AddPerlinHeighField(position=[0.0, -6.0, 0.0], euler=[0.0,0.0,0.0],
                           size=[8.0, 6.0], height_scale=0.4, negative_height=0.3,
                           image_width=512, img_height=512, smooth=80.0,
                           perlin_octaves=8, perlin_persistence=0.5, perlin_lacunarity=2.0,
                           output_hfield_image="large_perlin.png")

    # 8. 另一个高度场 (更崎岖)
    tg.AddPerlinHeighField(position=[8.0, 2.0, 0.0], euler=[0.0,0.0,0.5],
                           size=[6.0, 6.0], height_scale=0.5, negative_height=0.4,
                           image_width=512, img_height=512, smooth=50.0,
                           perlin_octaves=10, perlin_persistence=0.6, perlin_lacunarity=2.2,
                           output_hfield_image="extreme_perlin.png")

    tg.Save()
    print(f"Generated: {OUTPUT_SCENE_PATH}")
