using System;
using UnityEngine;
using RuggedSim.ROS;

namespace RuggedSim.Core
{
    /// <summary>
    /// Tracks deterministic simulation time and publishes /clock for ROS 2
    /// nodes running with use_sim_time:=true (e.g., FAST_LIO_ROS2, robot_state_publisher).
    /// </summary>
    [DefaultExecutionOrder(-1000)]
    public class SimClockManager : MonoBehaviour
    {
        public static SimClockManager Instance { get; private set; }

        [Header("Simulation Stepping")]
        [Tooltip("Lockstep frame stepping via Time.captureDeltaTime so Unity sensors and physics stay aligned with /clock.")]
        public bool useLockstepCaptureDelta = false;

        [Tooltip("Target physics step in seconds (matches Gazebo 250 Hz / 0.004 s).")]
        public float fixedStepSeconds = 0.004f;

        [Tooltip("Publish /clock every N fixed physics steps.")]
        [Min(1)]
        public int publishEveryNSteps = 1;

        public MonoBehaviour transportBehaviour;
        private IRosTransport _transport;

        public double SimTimeSeconds { get; private set; }
        public long SimTimeNanoseconds { get; private set; }
        private int _stepCounter;

        public RosTime CurrentRosTime => RosTime.FromNanoseconds(SimTimeNanoseconds);

        private void Awake()
        {
            if (Instance != null && Instance != this)
            {
                Destroy(gameObject);
                return;
            }
            Instance = this;

            if (fixedStepSeconds > 0f)
            {
                Time.fixedDeltaTime = fixedStepSeconds;
            }

            if (useLockstepCaptureDelta)
            {
                Time.captureDeltaTime = Time.fixedDeltaTime;
            }

            _transport = transportBehaviour as IRosTransport;
        }

        public void SetTransport(IRosTransport transport)
        {
            _transport = transport;
        }

        private void FixedUpdate()
        {
            double dt = Time.fixedDeltaTime;
            SimTimeSeconds += dt;
            SimTimeNanoseconds = (long)Math.Round(SimTimeSeconds * 1e9);

            _stepCounter++;
            if (_transport != null && _stepCounter >= publishEveryNSteps)
            {
                _stepCounter = 0;
                _transport.PublishClock(CurrentRosTime);
            }
        }

        public void ResetClock()
        {
            SimTimeSeconds = 0.0;
            SimTimeNanoseconds = 0L;
            _stepCounter = 0;
        }
    }
}
