# D415 Gazebo camera

RGB: 1280 x 720, 30 Hz, nominal horizontal FOV 69 degrees.
The camera publishes CameraInfo for these pinhole settings; IBVS reads it at runtime.
Housing: simplified 99 x 23 x 20 mm box, not the official CAD mesh.
Existing approximate optical pose relative to the flange is retained. The mount JSON is config/camera_mount.json. Hardware extrinsics require calibration.
Only the Gazebo RGB camera is modeled; depth, rolling shutter, and hardware noise are not simulated.
Restart the Gazebo world to regenerate the sensor and housing. Restarting the servo alone does not reload the world.
Historical CoppeliaSim D455 scenes are archived outside the active project.

Sources:
https://www.realsenseai.com/products/d415-family/
https://www.realsenseai.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf
