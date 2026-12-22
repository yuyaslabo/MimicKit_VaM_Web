using UnityEngine;
using System;
using System.Net;
using System.Net.Sockets;

public class Receiver_mimickit : MVRScript
{
    private UdpClient _udpClient;
    private JSONStorableFloat _portParam;
	public int UDP_PORT = 9998;

    // ============================================================
    // Configuration
    // ============================================================

    // Head facing in abdomen2Control space. Angles are (yaw right, elevation up).
    private const int FACE_ROOT = 0;
    private const int FACE_HEAD = 2;
    private const float FACE_IDLE_SECONDS = 1.0f;
    private const float FACE_IDLE_METERS = 0.15f;
    private const float FACE_IDLE_DEGREES = 20f;
    private const float FACE_SAMPLE_SECONDS = 0.5f;
    private const float FACE_REAR_HALF_ANGLE = 30f;
    private const float FACE_MAX_YAW = 80f;
    private const float FACE_MAX_ELEVATION = 80f;
    private const float FACE_GAIN = 0.65f;
    private const float FACE_TIME_CONSTANT = 0.75f;
    // Vary the turn response by remaining correction, in degrees.
    private const float FACE_EASE_NEAR = 5f;
    private const float FACE_EASE_FAR = 35f;
    private const float FACE_NEAR_SPEED = 18f;
    private const float FACE_FAR_SPEED = 55f;
    private const float FACE_NEAR_TIME = 0.95f;
    private const float FACE_FAR_TIME = 0.45f;
    private const float FACE_RETURN_SPEED_MIN = 8f;
    private const float FACE_RETURN_SPEED_MAX = 18f;
    private const float FACE_PACKET_TIMEOUT = 0.5f;

    // Subtle head motion. Set both strength and sample jitter to zero
    // for the original fixed-interval tracking.
    private const float FACE_SAMPLE_JITTER = 0.10f;
    private const float FACE_DRIFT_STRENGTH = 1.0f;
    private const float FACE_DRIFT_YAW = 1.5f;
    private const float FACE_DRIFT_PITCH = 0.9f;
    private const float FACE_DRIFT_MIN_TIME = 1.5f;
    private const float FACE_DRIFT_MAX_TIME = 4f;
    private const float FACE_DRIFT_TAU = 1.2f;
    private const float FACE_ROLL_RANGE = 1.0f;
    private const float FACE_ROLL_MIN_TIME = 3f;
    private const float FACE_ROLL_MAX_TIME = 8f;
    private const float FACE_ROLL_TAU = 2f;
    private const float FACE_DRIFT_RELEASE_TAU = 1.2f;

    private Vector3 _faceDrift; // yaw, elevation, local roll in degrees
    private Vector3 _faceDriftGoal;
    private float _nextFaceDrift;
    private float _nextFaceRoll;

    // Positive elevations only, in abdomen2Control space.
    private const float FACE_YAW_FADE_START = 60f;
    private const float FACE_YAW_FADE_END = 80f;
    private const float FACE_REAR_HOLD_ENTER = 80f;
    private const float FACE_REAR_HOLD_EXIT = 75f;
    private bool _faceRearHeld;
    private bool _faceInRear;

    private float _faceLastPacket = -100f;
    private bool _faceAnchored;
    private Vector3 _faceAnchorPos;
    private Quaternion _faceAnchorRot;
    private float _faceStillSince;
    private float _faceNextSample;
    private Vector2 _faceGoal;
    private Vector2 _faceOffset;
    private Vector2 _faceVelocity;
    private float _faceWeight;
    private float _faceWeightVelocity;
    private bool _faceWasTracking;
    private float _faceReturnSpeed = FACE_RETURN_SPEED_MIN;
    private const float FACE_BLEND_TIME = 0.30f;

    private Vector2 FaceAngles(Vector3 v)
    {
        return new Vector2(Mathf.Atan2(v.x, v.z) * Mathf.Rad2Deg,
            Mathf.Atan2(v.y, Mathf.Sqrt(v.x * v.x + v.z * v.z)) * Mathf.Rad2Deg);
    }

    private Vector2 FaceLimit(Vector2 angles)
    {
        return new Vector2(Mathf.Clamp(angles.x, -FACE_MAX_YAW, FACE_MAX_YAW),
            Mathf.Clamp(angles.y, -FACE_MAX_ELEVATION, FACE_MAX_ELEVATION));
    }

    private Quaternion FaceDirection(Vector2 angles)
    {
        return Quaternion.Euler(-angles.y, angles.x, 0f);
    }

    private void UpdateFaceDrift(float now, float dt, bool track, float yawWeight)
    {
        if (!track)
        {
            _nextFaceDrift = _nextFaceRoll = 0f;
            _faceDriftGoal = Vector3.zero;
            _faceDrift *= Mathf.Exp(-dt / FACE_DRIFT_RELEASE_TAU);
            if (_faceDrift.sqrMagnitude < 0.000001f)
                _faceDrift = Vector3.zero;
            return;
        }

        // Independent, held targets. Never feed these offsets into the HMD error.
        if (now >= _nextFaceDrift)
        {
            _nextFaceDrift = now + UnityEngine.Random.Range(FACE_DRIFT_MIN_TIME, FACE_DRIFT_MAX_TIME);
            _faceDriftGoal.x = UnityEngine.Random.Range(-FACE_DRIFT_YAW, FACE_DRIFT_YAW);
            _faceDriftGoal.y = UnityEngine.Random.Range(-FACE_DRIFT_PITCH, FACE_DRIFT_PITCH);
        }
        if (now >= _nextFaceRoll)
        {
            _nextFaceRoll = now + UnityEngine.Random.Range(FACE_ROLL_MIN_TIME, FACE_ROLL_MAX_TIME);
            _faceDriftGoal.z = UnityEngine.Random.Range(-FACE_ROLL_RANGE, FACE_ROLL_RANGE);
        }

        // Let the main turn settle first. Freeze yaw in the overhead cone.
        Vector2 error = _faceGoal - _faceOffset;
        error.x *= yawWeight;
        float activity = Mathf.SmoothStep(1f, 0f, Mathf.InverseLerp(4f, 16f, error.magnitude));
        Vector3 target = _faceDriftGoal * (FACE_DRIFT_STRENGTH * activity);
        float blend = 1f - Mathf.Exp(-dt / FACE_DRIFT_TAU);
        _faceDrift.x = Mathf.Lerp(_faceDrift.x, target.x, blend * yawWeight);
        _faceDrift.y = Mathf.Lerp(_faceDrift.y, target.y, blend);
        _faceDrift.z = Mathf.Lerp(_faceDrift.z, target.z, 1f - Mathf.Exp(-dt / FACE_ROLL_TAU));
    }

    private void ResetFacing()
    {
        _faceDrift = _faceDriftGoal = Vector3.zero;
        _nextFaceDrift = _nextFaceRoll = 0f;
        _faceAnchored = false;
        _faceGoal = Vector2.zero;
        _faceOffset = Vector2.zero;
        _faceVelocity = Vector2.zero;
        _faceWeight = 0f;
        _faceWeightVelocity = 0f;
        _faceWasTracking = false;
        _faceReturnSpeed = FACE_RETURN_SPEED_MIN;
        _faceNextSample = 0f;
        _faceRearHeld = false;
        _faceInRear = false;
    }

    private Quaternion ApplyHeadFacing(Transform atom, Vector3 headPos, Quaternion received)
    {
        if (_leapTimer > 0f || _recoveryTimer < LEAP_RECOVERY_DURATION)
        {
            ResetFacing();
            return received;
        }

        float now = Time.time;
        Quaternion root = atom.rotation * _applyRot[FACE_ROOT];
        Vector3 pos = atom.TransformPoint(_applyPos[FACE_ROOT]);
        // Compare against a fixed anchor so slow translation also breaks idle.
        if (now - _faceLastPacket > FACE_PACKET_TIMEOUT)
            _faceAnchored = false;
        else if (!_faceAnchored || Vector3.Distance(pos, _faceAnchorPos) > FACE_IDLE_METERS ||
                 Quaternion.Angle(root, _faceAnchorRot) > FACE_IDLE_DEGREES)
        {
            _faceAnchored = true;
            _faceAnchorPos = pos;
            _faceAnchorRot = root;
            _faceStillSince = now;
        }

        Quaternion invRoot = Quaternion.Inverse(root);
        Vector2 raw = FaceAngles(invRoot * (received * Vector3.forward));
        float yawWeight = 1f;
        bool track = _faceAnchored && now - _faceStillSince >= FACE_IDLE_SECONDS &&
                     SuperController.singleton != null && SuperController.singleton.centerCameraTarget != null;
        if (track)
        {
            Vector3 cameraPos = SuperController.singleton.centerCameraTarget.transform.position;
            Vector3 bearing = invRoot * (cameraPos - pos);
            Vector3 aim = invRoot * (cameraPos - headPos);
            // Root bearing is unreliable near vertical. Latch the last valid
            // rear decision, with hysteresis to avoid toggling at the boundary.
            Vector2 rootAngles = FaceAngles(bearing);
            if (rootAngles.y >= FACE_REAR_HOLD_ENTER)
                _faceRearHeld = true;
            else if (rootAngles.y <= FACE_REAR_HOLD_EXIT)
                _faceRearHeld = false;
            if (!_faceRearHeld)
                _faceInRear = Mathf.Abs(rootAngles.x) >= 180f - FACE_REAR_HALF_ANGLE;

            track = aim.sqrMagnitude > 0.0001f && !_faceInRear;
            Vector2 aimAngles = FaceAngles(aim);
            // Gate yaw every frame, including the interval between samples.
            float fade = Mathf.InverseLerp(FACE_YAW_FADE_START, FACE_YAW_FADE_END, aimAngles.y);
            yawWeight = Mathf.SmoothStep(1f, 0f, fade);
            if (track && now >= _faceNextSample)
            {
                // Sample only the uncorrected pose. Keep part of its slow motion too.
                _faceGoal = FaceLimit(raw + (aimAngles - raw) * FACE_GAIN) - raw;
                _faceNextSample = now + FACE_SAMPLE_SECONDS
                    + UnityEngine.Random.Range(-FACE_SAMPLE_JITTER, FACE_SAMPLE_JITTER);
            }
        }

        else
        {
            // No valid tracking session. Start neutral if reacquired overhead.
            _faceRearHeld = false;
            _faceInRear = false;
        }

        float dt = Time.deltaTime;
        // Blend acquisition and the limit correction without fading the
        // received head pose. Retain velocity across ordinary mode changes.
        if (dt > 0f)
        {
            _faceWeight = Mathf.SmoothDamp(_faceWeight, track ? 1f : 0f,
                ref _faceWeightVelocity, FACE_BLEND_TIME, Mathf.Infinity, dt);
        }
        // Choose once on the falling edge, after all tracking gates.
        if (_faceWasTracking && !track)
            _faceReturnSpeed = UnityEngine.Random.Range(FACE_RETURN_SPEED_MIN, FACE_RETURN_SPEED_MAX);
        _faceWasTracking = track;
        if (!track)
        {
            _faceNextSample = 0f;
            _faceGoal = Vector2.zero;
        }

        // Damp only the additive correction. On release, return from the
        // current offset without multiplying its magnitude by a falling weight.
        Vector2 target = _faceGoal * _faceWeight;
        if (track && yawWeight <= 0f)
        {
            _faceGoal.x = _faceOffset.x;
            target.x = _faceOffset.x;
            _faceVelocity.x = 0f;
        }
        if (dt > 0f)
        {
            float speed = _faceReturnSpeed;
            float smoothTime = FACE_TIME_CONSTANT;
            if (track)
            {
                // Use the actual blended goal. Suppressed yaw must not speed up pitch.
                Vector2 turn = target - _faceOffset;
                turn.x *= yawWeight;
                float t = Mathf.InverseLerp(FACE_EASE_NEAR, FACE_EASE_FAR, turn.magnitude);
                float response = Mathf.SmoothStep(0f, 1f, t);
                speed = Mathf.Lerp(FACE_NEAR_SPEED, FACE_FAR_SPEED, response);
                smoothTime = Mathf.Lerp(FACE_NEAR_TIME, FACE_FAR_TIME, response);
            }
            Vector2 next = Vector2.SmoothDamp(_faceOffset, target,
                ref _faceVelocity, smoothTime, speed, dt);
            if (track && yawWeight < 1f)
                next.x = Mathf.Lerp(_faceOffset.x, next.x, yawWeight);
            _faceOffset = next;
        }

        UpdateFaceDrift(now, dt, track, yawWeight);
        if (!track && _faceWeight < 0.00001f &&
            _faceOffset.sqrMagnitude < 0.000001f &&
            _faceVelocity.sqrMagnitude < 0.000001f &&
            _faceDrift.sqrMagnitude < 0.000001f)
        {
            _faceOffset = _faceVelocity = Vector2.zero;
            _faceWeight = _faceWeightVelocity = 0f;
            return received;
        }

        // At full weight the original limits apply. At zero weight the
        // live pose is unrestricted, even if it is already outside the cone.
        Vector2 drift = new Vector2(_faceDrift.x, _faceDrift.y);
        Vector2 desired = raw + _faceOffset + drift;
        Vector2 limited = Vector2.Lerp(desired, FaceLimit(desired), _faceWeight);
        Quaternion delta = FaceDirection(limited) * Quaternion.Inverse(FaceDirection(raw));
        Quaternion facing = root * delta * invRoot * received;
        return facing * Quaternion.AngleAxis(_faceDrift.z, Vector3.forward);
    }

    private const int BONE_COUNT = 19;

    // 19 bones
    // 3 position floats + 4 quaternion floats
    // 19 * 7 * 4 = 532 bytes
    private const int PACKET_SIZE = 532;

    private const float SMOOTH_SPEED = 30.0f;
    private const float HEAD_ROTATION_SMOOTH_SPEED = 5.0f;
    private const float LEAP_SMOOTH_SPEED = 0.5f;
    private const float LEAP_RESUME_TIMEOUT = 0.5f;
    private float _lastLeapFrameTime = -100f;
    private const float LEAP_POSITION_THRESHOLD = 0.5f;
    private const float LEAP_ROTATION_THRESHOLD = 100.0f;
    private const float LEAP_DURATION = 0.10f;
    private const float LEAP_RECOVERY_DURATION = 3.5f;
    private const bool ENABLE_LEAP_LOG = true;

    private const bool LEAP_DISABLE_COLLISION = true;
    private const bool LEAP_FREEZE_PHYSICS = false;
    private const bool LEAP_DISABLE_LIMB_CONTROLS = true;
    private bool _leapLimbsActive = false;
    private readonly FreeControllerV3[] _limbControllers = new FreeControllerV3[BONE_COUNT];
    private readonly FreeControllerV3.PositionState[] _savedLimbPosition = new FreeControllerV3.PositionState[BONE_COUNT];
    private readonly FreeControllerV3.RotationState[] _savedLimbRotation = new FreeControllerV3.RotationState[BONE_COUNT];

    private bool _leapPhysicsActive = false;
    private bool _savedCollision;
    private bool _savedFreeze;
    private JSONStorableBool _freezeParam;

    private float _leapTimer = 0.0f;
    private float _recoveryTimer = LEAP_RECOVERY_DURATION;
    private bool _hasPreviousBoneFrame = false;
    private readonly object _receiveLock = new object();

    private readonly string[] _targetIDs = {
    "abdomen2Control",
    "chestControl",
    "headControl",
    "rHandControl",
    "lHandControl",
    "rFootControl",
    "lFootControl",
    "rElbowControl",
    "lElbowControl",
    "rKneeControl",
    "lKneeControl",
    "rArmControl",
    "lArmControl",
    "rThighControl",
    "lThighControl",
    "rShoulderControl",
    "lShoulderControl",
    "rToeControl",
    "lToeControl"
	};

    // ============================================================
    // VaM controllers
    // ============================================================

    private Transform[] _bones =
        new Transform[BONE_COUNT];

    // ============================================================
    // Receive buffers
    // ============================================================

    private Vector3[] _receivePos =
        new Vector3[BONE_COUNT];

    private Quaternion[] _receiveRot =
        new Quaternion[BONE_COUNT];

    // ============================================================
    // Apply buffers
    // ============================================================

    private Vector3[] _applyPos =
        new Vector3[BONE_COUNT];

    private Quaternion[] _applyRot =
        new Quaternion[BONE_COUNT];

    // ============================================================
    // State
    // ============================================================

    private bool _hasReceivedData = false;

    // ============================================================
    // Reusable float buffer
    //
    // Important:
    // Do NOT allocate a new byte[4] every time.
    // This buffer is reused for every float.
    // ============================================================

    private byte[] _floatBytes =
        new byte[4];

    // ============================================================
    // Initialization
    // ============================================================

    public override void Init()
    {
        _portParam = new JSONStorableFloat(
            "Port Number",
            UDP_PORT,
            1024f,
            65535f,
            true,
            true
        );

        _portParam.setCallbackFunction =
            delegate(float val)
            {
                RestartUDP();
            };

        UIDynamicSlider slider =
            CreateSlider(_portParam);

        if (slider != null)
        {
            slider.valueFormat = "F0";
            slider.quickButtonsEnabled = true;
        }

        RegisterFloat(_portParam);

        // --------------------------------------------------------
        // Find VaM controllers
        // --------------------------------------------------------

        if (containingAtom != null &&
            containingAtom.freeControllers != null)
        {
            foreach (FreeControllerV3 ctrl
                in containingAtom.freeControllers)
            {
                if (ctrl == null)
                    continue;

                int index =
                    GetBoneIndex(ctrl.name);

                if (index >= 0)
                {
                    if (index >= 3)
                        _limbControllers[index] = ctrl;

                    _bones[index] =
                        ctrl.transform;

                    _receivePos[index] =
                        ctrl.transform.localPosition;

                    _receiveRot[index] =
                        ctrl.transform.localRotation;

                    _applyPos[index] =
                        ctrl.transform.localPosition;

                    _applyRot[index] =
                        ctrl.transform.localRotation;

                    // ------------------------------------------------
                    // Hand rotation
                    // ------------------------------------------------

                    /* if (ctrl.name == "headControl")
                    {
                        JSONStorableFloat rotForce =
                            ctrl.GetFloatJSONParam(
                                "holdRotationMaxForce"
                            );

                        if (rotForce != null)
                            rotForce.val = 50f;

                        JSONStorableFloat rotSpring =
                            ctrl.GetFloatJSONParam(
                                "holdRotationSpring"
                            );

                        if (rotSpring != null)
                            rotSpring.val = 50f;
                    }
					
					if (ctrl.name == "rHandControl" ||
                        ctrl.name == "lHandControl")
                    {
                        JSONStorableFloat rotForce =
                            ctrl.GetFloatJSONParam(
                                "holdPositionMaxForce"
                            );

                        if (rotForce != null)
                            rotForce.val = 400f;

                        JSONStorableFloat rotSpring =
                            ctrl.GetFloatJSONParam(
                                "holdPositionSpring"
                            );

                        if (rotSpring != null)
                            rotSpring.val = 400f;
                    } */

                    // ------------------------------------------------
                    // Controller state
                    // ------------------------------------------------

                    ctrl.currentPositionState =
                        FreeControllerV3.PositionState.On;

                    ctrl.currentRotationState =
                        FreeControllerV3.RotationState.On;

                    // Arm controls disabled
                    if (ctrl.name == "rShoulderControl" || ctrl.name == "lShoulderControl")
                    {
                        ctrl.currentPositionState =
                            FreeControllerV3.PositionState.Off;

                        ctrl.currentRotationState =
                            FreeControllerV3.RotationState.Off;
                    }
					if (ctrl.name == "rHandControl" || ctrl.name == "lHandControl" || ctrl.name == "rFootControl" || ctrl.name == "lFootControl"|| ctrl.name == "rElbowControl" || ctrl.name == "lElbowControl" 
					|| ctrl.name == "rKneeControl" || ctrl.name == "lKneeControl" ||  ctrl.name == "rToeControl" || ctrl.name == "lToeControl" || ctrl.name == "rArmControl" || ctrl.name == "lArmControl" )
                    {
                        ctrl.currentPositionState =
                            FreeControllerV3.PositionState.On;

                        ctrl.currentRotationState =
                            FreeControllerV3.RotationState.On;
                    }
					if (ctrl.name == "rThighControl" || ctrl.name == "lThighControl")
                    {
                        ctrl.currentPositionState =
                            FreeControllerV3.PositionState.On;

                        ctrl.currentRotationState =
                            FreeControllerV3.RotationState.On;
                    }

                    // Fixed position spring for all enabled position controllers.
                    if (ctrl.currentPositionState ==
                        FreeControllerV3.PositionState.On)
                    {
                        JSONStorableFloat positionSpring =
                            ctrl.GetFloatJSONParam("holdPositionSpring");

                        if (positionSpring != null)
                            positionSpring.val = 1000f;
                    }
                }
                else
                {
                    if (ctrl.name == "pelvisControl")
					{
						ctrl.currentPositionState =
							FreeControllerV3.PositionState.Off;

						ctrl.currentRotationState =
							FreeControllerV3.RotationState.Off;
					}
					else
					{
						ctrl.currentPositionState =
							FreeControllerV3.PositionState.Off;

						ctrl.currentRotationState =
							FreeControllerV3.RotationState.Off;
					}
                }
            }
        }

        RestartUDP();
    }

    // ============================================================
    // Bone index
    // ============================================================

    private int GetBoneIndex(string id)
	{
		if (id == "abdomen2Control") return 0;
		if (id == "chestControl") return 1;
		if (id == "headControl") return 2;

		if (id == "rHandControl") return 3;
		if (id == "lHandControl") return 4;

		if (id == "rFootControl") return 5;
		if (id == "lFootControl") return 6;

		if (id == "rElbowControl") return 7;
		if (id == "lElbowControl") return 8;

		if (id == "rKneeControl") return 9;
		if (id == "lKneeControl") return 10;

		if (id == "rArmControl") return 11;
		if (id == "lArmControl") return 12;

		if (id == "rThighControl") return 13;
		if (id == "lThighControl") return 14;

		if (id == "rShoulderControl") return 15;
		if (id == "lShoulderControl") return 16;

		if (id == "rToeControl") return 17;
		if (id == "lToeControl") return 18;

		return -1;
	}

    // ============================================================
    // UDP restart
    // ============================================================

    private void RestartUDP()
    {
        RestoreLeapLimbs();
        RestoreLeapPhysics();
        CloseUDP();
        lock (_receiveLock)
        {
            _hasReceivedData = false;
        }
        _hasPreviousBoneFrame = false;
        _leapTimer = 0.0f;
        _recoveryTimer = LEAP_RECOVERY_DURATION;

        try
        {
            int port =
                (int)_portParam.val;

            _udpClient =
                new UdpClient(port);

            _udpClient.BeginReceive(
                new AsyncCallback(ReceiveCallback),
                null
            );

            SuperController.LogMessage(
                "UDP Binary Receiver: Listening on port " +
                port +
                " / Packet=" +
                PACKET_SIZE +
                " bytes"
            );
        }
        catch (Exception e)
        {
            SuperController.LogError(
                "UDP Error: " +
                e.Message
            );
        }
    }

    // ============================================================
    // UDP callback
    // ============================================================

    private void ReceiveCallback(IAsyncResult ar)
    {
        try
        {
            if (_udpClient == null)
                return;

            IPEndPoint remoteEP =
                new IPEndPoint(
                    IPAddress.Any,
                    0
                );

            byte[] data =
                _udpClient.EndReceive(
                    ar,
                    ref remoteEP
                );

            // ----------------------------------------------------
            // Only accept exactly 532 byte packets
            // ----------------------------------------------------

            if (data != null &&
                data.Length == PACKET_SIZE)
            {
                lock (_receiveLock)
                {
                    ParsePacket(data);
                    _hasReceivedData = true;
                }
            }

            // ----------------------------------------------------
            // Continue receiving
            // ----------------------------------------------------

            if (_udpClient != null)
            {
                _udpClient.BeginReceive(
                    new AsyncCallback(ReceiveCallback),
                    null
                );
            }
        }
        catch (Exception)
        {
            // UDP shutdown / malformed packet
        }
    }

    // ============================================================
    // Binary parser
    // ============================================================

    private void ParsePacket(byte[] data)
    {
        int offset = 0;
        int i;

        for (i = 0; i < BONE_COUNT; i++)
        {
            float px =
                ReadFloat(data, offset);
            offset += 4;

            float py =
                ReadFloat(data, offset);
            offset += 4;

            float pz =
                ReadFloat(data, offset);
            offset += 4;

            float qx =
                ReadFloat(data, offset);
            offset += 4;

            float qy =
                ReadFloat(data, offset);
            offset += 4;

            float qz =
                ReadFloat(data, offset);
            offset += 4;

            float qw =
                ReadFloat(data, offset);
            offset += 4;

            _receivePos[i] =
                new Vector3(
                    px,
                    py,
                    pz
                );

            _receiveRot[i] =
                new Quaternion(
                    qx,
                    qy,
                    qz,
                    qw
                );
        }
    }

    // ============================================================
    // Compatible float parser for old .NET
    //
    // Little Endian IEEE754 float32
    //
    // BitConverter.Int32BitsToSingle()
    // is NOT used because VaM's old .NET
    // does not provide it.
    // ============================================================

    private float ReadFloat(
        byte[] data,
        int offset)
    {
        _floatBytes[0] =
            data[offset];

        _floatBytes[1] =
            data[offset + 1];

        _floatBytes[2] =
            data[offset + 2];

        _floatBytes[3] =
            data[offset + 3];

        return BitConverter.ToSingle(
            _floatBytes,
            0
        );
    }

    // ============================================================
    // Unity Update
    // ============================================================

    
	public void Update()
	{
        if (containingAtom == null || containingAtom.mainController == null)
            return;

        int i;
        int leapBoneIndex = -1;
        float leapDistance = 0.0f;
        float leapAngle = 0.0f;

        bool checkLivePose = false;
        float packetTime = Time.realtimeSinceStartup;
        bool newFrame = false;
        Vector3 previousPos = _applyPos[0];
        Quaternion previousRot = _applyRot[0];
        lock (_receiveLock)
        {
            if (_hasReceivedData)
            {
                newFrame = true;
                checkLivePose = !_hasPreviousBoneFrame ||
                    packetTime - _lastLeapFrameTime >= LEAP_RESUME_TIMEOUT;
                _lastLeapFrameTime = packetTime;
                for (i = 0; i < BONE_COUNT; i++)
                {
                    _applyPos[i] = _receivePos[i];
                    _applyRot[i] = _receiveRot[i];
                }
                if (Time.time - _faceLastPacket > FACE_PACKET_TIMEOUT)
                    _faceAnchored = false;
                _faceLastPacket = Time.time;
                _hasPreviousBoneFrame = true;
                _hasReceivedData = false;
            }
        }

        if (!_hasPreviousBoneFrame)
            return;

        Transform rootT = containingAtom.mainController.transform;
        Quaternion rootRotation = rootT.rotation;

        // Only abdomen2Control triggers Leap. Use the live CP at startup/resume.
        if (newFrame && (!checkLivePose || _bones[0] != null))
        {
            if (checkLivePose)
            {
                previousPos = _bones[0].position;
                previousRot = _bones[0].rotation;
            }
            Vector3 targetPos = checkLivePose ? rootT.TransformPoint(_applyPos[0]) : _applyPos[0];
            Quaternion targetRot = checkLivePose ? rootRotation * _applyRot[0] : _applyRot[0];
            leapDistance = Vector3.Distance(previousPos, targetPos);
            leapAngle = Quaternion.Angle(previousRot, targetRot);
            if (leapDistance > LEAP_POSITION_THRESHOLD || leapAngle > LEAP_ROTATION_THRESHOLD)
                leapBoneIndex = 0;
        }

        float smoothSpeed = SMOOTH_SPEED;
        float headRotationSpeed = HEAD_ROTATION_SMOOTH_SPEED;
        if (leapBoneIndex >= 0)
        {
            BeginLeapPhysics();
            BeginLeapLimbs();
            _leapTimer = LEAP_DURATION;
            _recoveryTimer = 0.0f;
            if (ENABLE_LEAP_LOG)
            {
                bool positionLeap = leapDistance > LEAP_POSITION_THRESHOLD;
                bool rotationLeap = leapAngle > LEAP_ROTATION_THRESHOLD;
                string trigger = positionLeap && rotationLeap ? "POSITION + ROTATION" :
                    (positionLeap ? "POSITION" : "ROTATION");
    
                SuperController.LogMessage(
                    "[MimickitUDPReceiver] Leap: " + _targetIDs[leapBoneIndex] +
                    (checkLivePose ? " / First or resumed UDP" : "") +
                    " / Trigger=" + trigger +
                    " / Pos=" + leapDistance.ToString("F3") + " m" +
                    " (threshold=" + LEAP_POSITION_THRESHOLD.ToString("F3") + " m)" +
                    " / Rot=" + leapAngle.ToString("F1") + " deg" +
                    " (threshold=" + LEAP_ROTATION_THRESHOLD.ToString("F1") + " deg)");
            }
        }

        // Run interpolation and timers on every Unity frame.
        if (_leapTimer > 0.0f)
        {
            smoothSpeed = LEAP_SMOOTH_SPEED;
            headRotationSpeed = LEAP_SMOOTH_SPEED;
            _leapTimer = Mathf.Max(0.0f, _leapTimer - Time.deltaTime);
        }
        else if (_recoveryTimer < LEAP_RECOVERY_DURATION)
        {
            _recoveryTimer = Mathf.Min(LEAP_RECOVERY_DURATION,
                _recoveryTimer + Time.deltaTime);
            float t = Mathf.Clamp01(_recoveryTimer / LEAP_RECOVERY_DURATION);
            smoothSpeed = Mathf.SmoothStep(LEAP_SMOOTH_SPEED, SMOOTH_SPEED, t);
            headRotationSpeed = Mathf.SmoothStep(LEAP_SMOOTH_SPEED, HEAD_ROTATION_SMOOTH_SPEED, t);
        }

        if (_leapTimer <= 0.0f && _recoveryTimer >= LEAP_RECOVERY_DURATION)
        {
            RestoreLeapLimbs();
            RestoreLeapPhysics();
        }

        float smooth = Mathf.Clamp01(Time.deltaTime * smoothSpeed);
        float headRotationSmooth = Mathf.Clamp01(Time.deltaTime * headRotationSpeed);

		// --------------------------------------------------------
		// Apply to VaM
		// --------------------------------------------------------

		for (i = 0; i < BONE_COUNT; i++)
		{
			Transform bone = _bones[i];

			if (bone == null)
				continue;

			Vector3 worldTargetPos =
				rootT.TransformPoint(_applyPos[i]);

			bone.position = Vector3.Lerp(
				bone.position,
				worldTargetPos,
				smooth
			);

			Quaternion worldTargetRot =
				rootRotation * _applyRot[i];

            if (i == FACE_HEAD)
                worldTargetRot = ApplyHeadFacing(rootT, worldTargetPos, worldTargetRot);

			bone.rotation = Quaternion.Slerp(
				bone.rotation,
				worldTargetRot,
				i == FACE_HEAD ? headRotationSmooth : smooth
			);
		}
	}


    // ============================================================
    // Cleanup
    // ============================================================

    private void BeginLeapLimbs()
    {
        if (!LEAP_DISABLE_LIMB_CONTROLS || _leapLimbsActive)
            return;

        _leapLimbsActive = true;
        for (int i = 3; i < BONE_COUNT; i++)
        {
            FreeControllerV3 ctrl = _limbControllers[i];
            if (ctrl == null)
                continue;

            _savedLimbPosition[i] = ctrl.currentPositionState;
            _savedLimbRotation[i] = ctrl.currentRotationState;
            ctrl.currentPositionState = FreeControllerV3.PositionState.Off;
            ctrl.currentRotationState = FreeControllerV3.RotationState.Off;
        }
    }

    private void RestoreLeapLimbs()
    {
        if (!_leapLimbsActive)
            return;

        _leapLimbsActive = false;
        for (int i = 3; i < BONE_COUNT; i++)
        {
            FreeControllerV3 ctrl = _limbControllers[i];
            if (ctrl == null)
                continue;

            ctrl.currentPositionState = _savedLimbPosition[i];
            ctrl.currentRotationState = _savedLimbRotation[i];
        }
    }

    private void BeginLeapPhysics()
    {
        if (_leapPhysicsActive || containingAtom == null)
            return;

        _freezeParam = null;
        if (LEAP_FREEZE_PHYSICS)
        {
            JSONStorable control = containingAtom.GetStorableByID("AtomControl");
            if (control != null)
                _freezeParam = control.GetBoolJSONParam("freezePhysics");
            if (_freezeParam == null)
                SuperController.LogError("[MimickitUDPReceiver] freezePhysics parameter not found; using collision control only.");
        }
        _savedCollision = containingAtom.collisionEnabled;
        if (_freezeParam != null)
            _savedFreeze = _freezeParam.val;
        _leapPhysicsActive = true;
        if (LEAP_DISABLE_COLLISION)
            containingAtom.collisionEnabled = false;
        if (_freezeParam != null)
            _freezeParam.val = true;
    }

    private void RestoreLeapPhysics()
    {
        if (!_leapPhysicsActive)
            return;
        _leapPhysicsActive = false;
        if (_freezeParam != null)
            _freezeParam.val = _savedFreeze;
        if (containingAtom != null && LEAP_DISABLE_COLLISION)
            containingAtom.collisionEnabled = _savedCollision;
        _freezeParam = null;
    }

    public void OnDisable()
    {
        ResetFacing();
        _faceLastPacket = -100f;
        _hasPreviousBoneFrame = false;
        RestoreLeapLimbs();
        RestoreLeapPhysics();
        _leapTimer = 0.0f;
        _recoveryTimer = LEAP_RECOVERY_DURATION;
    }

    private void CloseUDP()
    {
        if (_udpClient != null)
        {
            try
            {
                _udpClient.Close();
            }
            catch (Exception)
            {
            }

            _udpClient = null;
        }
    }

    public void OnDestroy()
    {
        RestoreLeapLimbs();
        RestoreLeapPhysics();
        CloseUDP();
    }
}