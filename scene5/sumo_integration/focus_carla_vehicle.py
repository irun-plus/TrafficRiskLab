import carla
import time

client = carla.Client("127.0.0.1", 2000)
client.set_timeout(20.0)

world = client.get_world()

print("Current map:", world.get_map().name)

# 这里填你日志里生成的 CARLA actor id
candidate_ids = [25, 26, 27]

target = None
for actor_id in candidate_ids:
    actor = world.get_actor(actor_id)
    if actor is not None:
        target = actor
        break

if target is None:
    print("Could not find actors:", candidate_ids)
    print("All actors:")
    for a in world.get_actors():
        print(a.id, a.type_id)
    raise SystemExit

tf = target.get_transform()
loc = tf.location

print("Target actor:", target.id, target.type_id)
print("Location:", loc)
print("Rotation:", tf.rotation)

spectator = world.get_spectator()

# 放到车辆后上方
back_distance = 20.0
height = 12.0

yaw_rad = tf.rotation.yaw * 3.1415926 / 180.0

camera_loc = carla.Location(
    x=loc.x - back_distance,
    y=loc.y,
    z=loc.z + height
)

camera_rot = carla.Rotation(
    pitch=-30.0,
    yaw=tf.rotation.yaw,
    roll=0.0
)

spectator.set_transform(carla.Transform(camera_loc, camera_rot))

print("Spectator moved.")
time.sleep(1)
