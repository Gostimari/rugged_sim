using UnityEngine;

namespace RuggedSim.Visuals
{
    /// <summary>
    /// Simple third-person orbit/follow camera with optional free-fly mode.
    /// Hold right mouse button to orbit, scroll wheel to zoom, press F to toggle follow.
    /// </summary>
    public class SpectatorCameraController : MonoBehaviour
    {
        public Transform target;
        public float distance = 5.5f;
        public float minDistance = 1.5f;
        public float maxDistance = 40.0f;
        public float yawDeg = 35.0f;
        public float pitchDeg = 22.0f;
        public float orbitSensitivity = 3.0f;
        public float zoomSensitivity = 2.0f;
        public float freeFlySpeed = 8.0f;
        public Vector3 targetOffset = new Vector3(0f, 0.6f, 0f);
        public bool followMode = true;

        private void LateUpdate()
        {
            if (Input.GetKeyDown(KeyCode.F))
            {
                followMode = !followMode;
            }

            if (Input.GetMouseButton(1))
            {
                yawDeg += Input.GetAxis("Mouse X") * orbitSensitivity;
                pitchDeg = Mathf.Clamp(pitchDeg - Input.GetAxis("Mouse Y") * orbitSensitivity, -80f, 80f);
            }

            if (followMode && target != null)
            {
                float scroll = Input.GetAxis("Mouse ScrollWheel");
                if (Mathf.Abs(scroll) > 1e-4f)
                {
                    distance = Mathf.Clamp(distance - scroll * zoomSensitivity * distance * 0.5f, minDistance, maxDistance);
                }

                Quaternion rot = Quaternion.Euler(pitchDeg, yawDeg, 0f);
                Vector3 focus = target.position + targetOffset;
                transform.position = focus - rot * Vector3.forward * distance;
                transform.LookAt(focus);
            }
            else
            {
                transform.rotation = Quaternion.Euler(pitchDeg, yawDeg, 0f);
                Vector3 move = Vector3.zero;
                if (Input.GetKey(KeyCode.W)) move += transform.forward;
                if (Input.GetKey(KeyCode.S)) move -= transform.forward;
                if (Input.GetKey(KeyCode.D)) move += transform.right;
                if (Input.GetKey(KeyCode.A)) move -= transform.right;
                if (Input.GetKey(KeyCode.E)) move += Vector3.up;
                if (Input.GetKey(KeyCode.Q)) move -= Vector3.up;
                transform.position += move * freeFlySpeed * Time.unscaledDeltaTime;
            }
        }

        public void SnapToTarget()
        {
            if (target == null) return;
            Quaternion rot = Quaternion.Euler(pitchDeg, yawDeg, 0f);
            Vector3 focus = target.position + targetOffset;
            transform.position = focus - rot * Vector3.forward * distance;
            transform.LookAt(focus);
        }
    }
}
