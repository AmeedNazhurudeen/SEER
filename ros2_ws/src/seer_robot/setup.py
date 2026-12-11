from setuptools import find_packages, setup

N = "seer_robot.nodes"
setup(name="seer_robot", version="0.2.0", packages=find_packages(exclude=["test"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/seer_robot"]), ("share/seer_robot", ["package.xml"])],
      install_requires=["setuptools"], zip_safe=True, maintainer="Ameed Nazhurudeen", maintainer_email="noreply@example.com",
      description="SEER ROV nodes", license="Proprietary",
      entry_points={"console_scripts": [f"{n} = {N}.{m}:main" for n, m in (
          ("sim_world", "sim_world"), ("fc_sim", "fc_sim"), ("ardusub_link", "ardusub_link"), ("teleop", "teleop"), ("autopilot", "autopilot_node"),
          ("payload_manager", "payload_manager"), ("data_logger", "data_logger"), ("status", "status_node"))]})
