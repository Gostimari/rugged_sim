using UnityEngine;

namespace RuggedSim.Core
{
    /// <summary>
    /// Converts poses, vectors, scales, and angular velocities between
    /// ROS/Gazebo right-handed Z-up (FLU / ENU: +X forward/east, +Y left/north, +Z up)
    /// and Unity left-handed Y-up (+X right, +Y up, +Z forward).
    /// </summary>
    public static class RosCoordinateConversion
    {
        public static Vector3 RosToUnityPosition(Vector3 ros)
        {
            return new Vector3(-ros.y, ros.z, ros.x);
        }

        public static Vector3 UnityToRosPosition(Vector3 unity)
        {
            return new Vector3(unity.z, -unity.x, unity.y);
        }

        public static Vector3 RosToUnityDirection(Vector3 ros)
        {
            return new Vector3(-ros.y, ros.z, ros.x);
        }

        public static Vector3 UnityToRosDirection(Vector3 unity)
        {
            return new Vector3(unity.z, -unity.x, unity.y);
        }

        /// <summary>
        /// Converts a positive scale vector from ROS (X fwd, Y left, Z up)
        /// to Unity (X right, Y up, Z fwd).
        /// </summary>
        public static Vector3 RosToUnityScale(Vector3 rosScale)
        {
            return new Vector3(rosScale.y, rosScale.z, rosScale.x);
        }

        /// <summary>
        /// Converts a rotation quaternion from ROS right-handed Z-up to
        /// Unity left-handed Y-up.
        /// </summary>
        public static Quaternion RosToUnityRotation(Quaternion ros)
        {
            return new Quaternion(ros.y, -ros.z, -ros.x, ros.w);
        }

        /// <summary>
        /// Converts a rotation quaternion from Unity left-handed Y-up to
        /// ROS right-handed Z-up.
        /// </summary>
        public static Quaternion UnityToRosRotation(Quaternion unity)
        {
            return new Quaternion(-unity.z, unity.x, -unity.y, unity.w);
        }

        /// <summary>
        /// Converts SDF/URDF roll-pitch-yaw (radians, extrinsic XYZ / intrinsic ZYX)
        /// into a Unity rotation quaternion.
        /// </summary>
        public static Quaternion RosRpyToUnityRotation(float rollRad, float pitchRad, float yawRad)
        {
            float hr = rollRad * 0.5f;
            float hp = pitchRad * 0.5f;
            float hy = yawRad * 0.5f;

            float cr = Mathf.Cos(hr);
            float sr = Mathf.Sin(hr);
            float cp = Mathf.Cos(hp);
            float sp = Mathf.Sin(hp);
            float cy = Mathf.Cos(hy);
            float sy = Mathf.Sin(hy);

            Quaternion rosQ = new Quaternion(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy
            );
            return RosToUnityRotation(rosQ);
        }

        /// <summary>
        /// Converts a ROS linear velocity vector to Unity space.
        /// </summary>
        public static Vector3 RosToUnityLinearVelocity(Vector3 rosVel)
        {
            return new Vector3(-rosVel.y, rosVel.z, rosVel.x);
        }

        /// <summary>
        /// Converts a Unity linear velocity vector to ROS space.
        /// </summary>
        public static Vector3 UnityToRosLinearVelocity(Vector3 unityVel)
        {
            return new Vector3(unityVel.z, -unityVel.x, unityVel.y);
        }

        /// <summary>
        /// Converts a Unity angular velocity (axial vector, left-handed) to
        /// ROS angular velocity (axial vector, right-handed). Handedness flip
        /// negates the mapped axial vector.
        /// </summary>
        public static Vector3 UnityToRosAngularVelocity(Vector3 unityAngVel)
        {
            return new Vector3(-unityAngVel.z, unityAngVel.x, -unityAngVel.y);
        }

        /// <summary>
        /// Converts a ROS angular velocity (right-handed) to Unity space.
        /// </summary>
        public static Vector3 RosToUnityAngularVelocity(Vector3 rosAngVel)
        {
            return new Vector3(rosAngVel.y, -rosAngVel.z, -rosAngVel.x);
        }

        /// <summary>
        /// Converts a planar 2D point from URDF track link frame (x forward, z up)
        /// into Unity local track frame (x right = -y, y up = z, z forward = x).
        /// </summary>
        public static Vector3 TrackXZToUnityLocal(float trackX, float trackZ, float trackY = 0f)
        {
            return new Vector3(-trackY, trackZ, trackX);
        }
    }
}
