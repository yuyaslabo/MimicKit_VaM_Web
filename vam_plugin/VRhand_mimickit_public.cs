using UnityEngine;
using System;
using System.Net;
using System.Net.Sockets;

public class VRHand_mimickit : MVRScript
{
    // IPアドレスの4要素を保持するスライダー用変数
    private JSONStorableFloat ipOctet1JSON;
    private JSONStorableFloat ipOctet2JSON;
    private JSONStorableFloat ipOctet3JSON;
    private JSONStorableFloat ipOctet4JSON;
    private JSONStorableFloat portJSON;

    // デフォルト値 (192.168.2.119)
    public float DEFAULT_IP_1 = 127f;
    public float DEFAULT_IP_2 = 0f;
    public float DEFAULT_IP_3 = 0f;
    public float DEFAULT_IP_4 = 1f;
    public int DEFAULT_PORT = 9999;

    private UdpClient udpClient;
    private IPEndPoint remoteEndPoint;

    private const float SEND_INTERVAL = 1f / 15f;
    private float timer = 0f;

    // Desktop double trigger: repeat every state for multiple 15 Hz UDP packets.
    // Sequence: OFF -> ON -> OFF -> ON -> OFF.
    // Three packets/state ~= 200 ms; rising-edge separation ~= 400 ms (< receiver 650 ms).
    // This prevents the receiver's latest-packet-only polling from skipping short edges.
    private const int DOUBLE_TRIGGER_PACKETS_PER_STATE = 3;
    private int leftDoubleTriggerPhase = 0;
    private int rightDoubleTriggerPhase = 0;
    private int leftDoubleTriggerPacketsRemaining = 0;
    private int rightDoubleTriggerPacketsRemaining = 0;

    // UI pose modes: 0 = controller, 1 = camera, 2 = straight down.
    // Primitive fields only; no Unity API calls during class initialization.
    private const int POSE_CONTROLLER = 0;
    private const int POSE_CAMERA = 1;
    private const int POSE_DOWNWARD = 2;
    private int leftDoubleTriggerPose = POSE_CONTROLLER;
    private int rightDoubleTriggerPose = POSE_CONTROLLER;

	
	private int logCounter = 0;

    public override void Init()
    {
        try
        {
            udpClient = new UdpClient();

            // 1. IPアドレス 第1オクテット (例: 192)
            ipOctet1JSON = new JSONStorableFloat("IP Octet 1", DEFAULT_IP_1, 0f, 255f, true, true);
            ipOctet1JSON.setCallbackFunction = delegate (float val) { UpdateEndPoint(); };
            UIDynamicSlider slider1 = CreateSlider(ipOctet1JSON);
            if (slider1 != null) { slider1.label = "IP Address [1]"; slider1.valueFormat = "F0"; slider1.quickButtonsEnabled = true; }
            RegisterFloat(ipOctet1JSON);

            // 2. IPアドレス 第2オクテット (例: 168)
            ipOctet2JSON = new JSONStorableFloat("IP Octet 2", DEFAULT_IP_2, 0f, 255f, true, true);
            ipOctet2JSON.setCallbackFunction = delegate (float val) { UpdateEndPoint(); };
            UIDynamicSlider slider2 = CreateSlider(ipOctet2JSON);
            if (slider2 != null) { slider2.label = "IP Address [2]"; slider2.valueFormat = "F0"; slider2.quickButtonsEnabled = true; }
            RegisterFloat(ipOctet2JSON);

            // 3. IPアドレス 第3オクテット (例: 2)
            ipOctet3JSON = new JSONStorableFloat("IP Octet 3", DEFAULT_IP_3, 0f, 255f, true, true);
            ipOctet3JSON.setCallbackFunction = delegate (float val) { UpdateEndPoint(); };
            UIDynamicSlider slider3 = CreateSlider(ipOctet3JSON);
            if (slider3 != null) { slider3.label = "IP Address [3]"; slider3.valueFormat = "F0"; slider3.quickButtonsEnabled = true; }
            RegisterFloat(ipOctet3JSON);

            // 4. IPアドレス 第4オクテット (例: 119)
            ipOctet4JSON = new JSONStorableFloat("IP Octet 4", DEFAULT_IP_4, 0f, 255f, true, true);
            ipOctet4JSON.setCallbackFunction = delegate (float val) { UpdateEndPoint(); };
            UIDynamicSlider slider4 = CreateSlider(ipOctet4JSON);
            if (slider4 != null) { slider4.label = "IP Address [4]"; slider4.valueFormat = "F0"; slider4.quickButtonsEnabled = true; }
            RegisterFloat(ipOctet4JSON);


            // 5. ポート番号の設定（既存の正常動作しているスライダー構成）
            portJSON = new JSONStorableFloat(
                "Port Number",
                DEFAULT_PORT,
                1024f,
                65535f,
                true,
                true
            );

            portJSON.setCallbackFunction = delegate (float val)
            {
                UpdateEndPoint();
            };

            UIDynamicSlider portSlider = CreateSlider(portJSON);
            if (portSlider != null)
            {
                portSlider.label = "Port Number";
                portSlider.valueFormat = "F0";
                portSlider.quickButtonsEnabled = true;
            }
            RegisterFloat(portJSON);


            // UI callbacks follow the original explicit button registration pattern.
            UIDynamicButton furnitureButton = CreateButton("Furniture Selection");
            if (furnitureButton != null)
            {
                furnitureButton.button.onClick.AddListener(delegate
                {
                    if (leftDoubleTriggerPhase > 0) return;
                    leftDoubleTriggerPose = POSE_CAMERA;
                    leftDoubleTriggerPhase = 5;
                    leftDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                });
            }

            UIDynamicButton followButton = CreateButton("Follow / Stay");
            if (followButton != null)
            {
                followButton.button.onClick.AddListener(delegate
                {
                    if (leftDoubleTriggerPhase > 0) return;
                    leftDoubleTriggerPose = POSE_DOWNWARD;
                    leftDoubleTriggerPhase = 5;
                    leftDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                });
            }

            UIDynamicButton directionButton = CreateButton("Set Direction (Walking mode only)");
            if (directionButton != null)
            {
                directionButton.button.onClick.AddListener(delegate
                {
                    if (rightDoubleTriggerPhase > 0) return;
                    rightDoubleTriggerPose = POSE_CAMERA;
                    rightDoubleTriggerPhase = 5;
                    rightDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                });
            }

            UIDynamicButton lookButton = CreateButton("Look at me (Walking mode only)");
            if (lookButton != null)
            {
                lookButton.button.onClick.AddListener(delegate
                {
                    if (rightDoubleTriggerPhase > 0) return;
                    rightDoubleTriggerPose = POSE_DOWNWARD;
                    rightDoubleTriggerPhase = 5;
                    rightDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                });
            }

            UIDynamicButton updateButton = CreateButton("Update Position (Furniture mode only)");
            if (updateButton != null)
            {
                updateButton.button.onClick.AddListener(delegate
                {
                    if (rightDoubleTriggerPhase > 0) return;
                    rightDoubleTriggerPose = POSE_CONTROLLER;
                    rightDoubleTriggerPhase = 5;
                    rightDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                });
            }

            // 初回のEndPoint構築
            UpdateEndPoint();
        }
        catch (Exception e)
        {
            SuperController.LogError("UDP Init Error: " + e.Message);
        }
    }

    // 4つのスライダーの値からIP文字列を組み立ててエンドポイントを更新する
    private void UpdateEndPoint()
    {
        try
        {
            if (ipOctet1JSON == null || ipOctet2JSON == null || ipOctet3JSON == null || ipOctet4JSON == null || portJSON == null) return;

            // 各スライダーのFloat値を丸めてIntに変換
            int o1 = Mathf.RoundToInt(ipOctet1JSON.val);
            int o2 = Mathf.RoundToInt(ipOctet2JSON.val);
            int o3 = Mathf.RoundToInt(ipOctet3JSON.val);
            int o4 = Mathf.RoundToInt(ipOctet4JSON.val);
            int currentPort = Mathf.RoundToInt(portJSON.val);

            // "192.168.2.119" のような文字列を動的に生成
            string currentIP = $"{o1}.{o2}.{o3}.{o4}";

            remoteEndPoint = new IPEndPoint(IPAddress.Parse(currentIP), currentPort);
            SuperController.LogMessage($"UDP Target Updated: {currentIP}:{currentPort}");
        }
        catch (Exception e)
        {
            SuperController.LogError("IP/Port Address Parse Error: " + e.Message);
        }
    }

    void Update()
    {
        timer += Time.deltaTime;
        if (timer < SEND_INTERVAL) return;
        timer = 0f;

        if (udpClient == null || remoteEndPoint == null) return;

        if (SuperController.singleton == null) return;
        if (SuperController.singleton.centerCameraTarget == null) return;

        Transform leftHand = SuperController.singleton.leftHand;
        Transform rightHand = SuperController.singleton.rightHand;
        Transform hmdTransform = SuperController.singleton.centerCameraTarget.transform;
        if (hmdTransform == null) return;

        bool leftDownward = leftDoubleTriggerPhase > 0 && leftDoubleTriggerPose == POSE_DOWNWARD;
        bool rightDownward = rightDoubleTriggerPhase > 0 && rightDoubleTriggerPose == POSE_DOWNWARD;
        if (leftDoubleTriggerPhase > 0 && leftDoubleTriggerPose != POSE_CONTROLLER)
            leftHand = hmdTransform;
        if (rightDoubleTriggerPhase > 0 && rightDoubleTriggerPose != POSE_CONTROLLER)
            rightHand = hmdTransform;

        if (leftHand == null || rightHand == null) return;

        float leftTrigger = SuperController.singleton.GetLeftGrabVal();
        float rightTrigger = SuperController.singleton.GetRightGrabVal();

        // Keep each simulated trigger state for multiple UDP sends.
        // The 23-float packet format and trigger timing are unchanged.
        if (leftDoubleTriggerPhase > 0)
            leftTrigger = (leftDoubleTriggerPhase == 4 || leftDoubleTriggerPhase == 2) ? 1f : 0f;
        if (rightDoubleTriggerPhase > 0)
            rightTrigger = (rightDoubleTriggerPhase == 4 || rightDoubleTriggerPhase == 2) ? 1f : 0f;
		
		/* logCounter++;
        if (logCounter >= 30)
        {
            Vector3 hmdPos = hmdTransform.position;
            SuperController.LogMessage($"[UDP Debug] HMD Pos: ({hmdPos.x:F2}, {hmdPos.y:F2}, {hmdPos.z:F2}) | L-Trig: {leftTrigger:F2} | R-Trig: {rightTrigger:F2}");
            logCounter = 0;
        } */

        byte[] payload = new byte[23 * 4];
        int offset = 0;

        WriteHandData(payload, ref offset, leftHand, leftDownward);
        CopyFloatToBuffer(payload, ref offset, leftTrigger);

        WriteHandData(payload, ref offset, rightHand, rightDownward);
        CopyFloatToBuffer(payload, ref offset, rightTrigger);
		
		WriteHandData(payload, ref offset, hmdTransform, false);

        try
        {
            udpClient.Send(payload, payload.Length, remoteEndPoint);
            // Advance only after a successful send. Never skip states if Update is late.
            if (leftDoubleTriggerPhase > 0)
            {
                leftDoubleTriggerPacketsRemaining--;
                if (leftDoubleTriggerPacketsRemaining <= 0)
                {
                    leftDoubleTriggerPhase--;
                    if (leftDoubleTriggerPhase == 0) leftDoubleTriggerPose = POSE_CONTROLLER;
                    leftDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                }
            }
            if (rightDoubleTriggerPhase > 0)
            {
                rightDoubleTriggerPacketsRemaining--;
                if (rightDoubleTriggerPacketsRemaining <= 0)
                {
                    rightDoubleTriggerPhase--;
                    if (rightDoubleTriggerPhase == 0) rightDoubleTriggerPose = POSE_CONTROLLER;
                    rightDoubleTriggerPacketsRemaining = DOUBLE_TRIGGER_PACKETS_PER_STATE;
                }
            }
        }
        catch (Exception)
        {
        }
    }

    private void WriteHandData(byte[] buffer, ref int offset, Transform hand, bool downward)
    {
        Vector3 pos = hand.position;
        // Fixed +90-degree X rotation (Unity forward +Z -> world -Y).
        // Construct only here, with literal components; no Quaternion.Euler call.
        Quaternion quat = hand.rotation;
        if (downward)
            quat = new Quaternion(0.70710678f, 0f, 0f, 0.70710678f);

        float posX = pos.x;
        float posY = pos.y + 0.2f; 
        float posZ = pos.z;

        float qX = quat.x;
        float qY = quat.y;
        float qZ = quat.z;
        float qW = quat.w;

        CopyFloatToBuffer(buffer, ref offset, posX);
        CopyFloatToBuffer(buffer, ref offset, posY);
        CopyFloatToBuffer(buffer, ref offset, posZ);
        CopyFloatToBuffer(buffer, ref offset, qX);
        CopyFloatToBuffer(buffer, ref offset, qY);
        CopyFloatToBuffer(buffer, ref offset, qZ);
        CopyFloatToBuffer(buffer, ref offset, qW);
    }

    private void CopyFloatToBuffer(byte[] buffer, ref int offset, float value)
    {
        byte[] bytes = BitConverter.GetBytes(value);
        Buffer.BlockCopy(bytes, 0, buffer, offset, 4);
        offset += 4;
    }

    void OnDestroy()
    {
        if (udpClient != null)
        {
            udpClient.Close();
            udpClient = null;
            SuperController.LogMessage("UDP Sender Closed.");
        }
    }
}
