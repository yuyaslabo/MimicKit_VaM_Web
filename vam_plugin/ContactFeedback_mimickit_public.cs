using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using UnityEngine;

public class ContactFeedback_mimickit : MVRScript
{
    private static readonly string[] Names = {
        "abdomen2Control", "chestControl", "headControl", "rHandControl", "lHandControl",
        "rFootControl", "lFootControl", "rElbowControl", "lElbowControl", "rKneeControl", "lKneeControl",
        "rArmControl", "lArmControl", "rThighControl", "lThighControl", "rShoulderControl", "lShoulderControl", "rToeControl", "lToeControl" };
    private readonly FreeControllerV3[] cp = new FreeControllerV3[19];
    private readonly Rigidbody[] body = new Rigidbody[19];
    private readonly List<MimicContactHandler> handlers = new List<MimicContactHandler>();
    private class Sample { public string key; public int side; public float time; }
    // Key: own collider + other collider, not a body-category name.
    private readonly List<Sample> contacts = new List<Sample>();
    private class GrabSetting {
        public FreeControllerV3 controller;
        public bool position, rotation;
    }
    private readonly List<GrabSetting> grabSettings = new List<GrabSetting>();
    private JSONStorableBool disableStandardGrab;
    private bool grabOverride;
    private readonly float[,] weights = new float[2,19];
    private readonly Vector3[,] initialError = new Vector3[2,19];
    private readonly bool[,] initialValid = new bool[2,19];
    private readonly bool[] sessionActive = new bool[2];
    private readonly float[] values = new float[57];
    private readonly byte[] packet = new byte[228];
    private readonly Vector3[] errors = new Vector3[19];
    private readonly float[,] changes = new float[2,19];
    private readonly int[] selected = new int[4];
    private readonly float[] scores = new float[4];
    private readonly bool[] valid = new bool[19];
    private JSONStorableFloat[] ip = new JSONStorableFloat[4];
    private JSONStorableFloat port;
    private JSONStorableBool debug;
    private UdpClient udp;
    private IPEndPoint endpoint;
    private float nextSend, nextLog;
    private bool ready;
    private const float SendInterval = 1f / 60f;
    private const float ContactTimeout = 0.12f;

    public override void Init()
    {
        try {
            float[] defaults = {127f,0f,0f,1f};
            for (int i=0;i<4;i++) {
                ip[i] = new JSONStorableFloat("IP Octet " + (i+1), defaults[i], 0f,255f,true,true);
                RegisterFloat(ip[i]);
                UIDynamicSlider ipSlider = CreateSlider(ip[i]);
                if (ipSlider != null) {
                    ipSlider.label = "IP Address[" + (i+1) + "]";
                    ipSlider.valueFormat = "F0";
                    if (ipSlider.slider != null) ipSlider.slider.wholeNumbers = true;
                }
            }
            port = new JSONStorableFloat("UDP Port",9997f,1f,65535f,true,true);
            RegisterFloat(port);
            UIDynamicSlider portSlider = CreateSlider(port);
            if (portSlider != null) {
                portSlider.label = "Port Number";
                portSlider.valueFormat = "F0";
                if (portSlider.slider != null) portSlider.slider.wholeNumbers = true;
            }
            debug = new JSONStorableBool("Debug Log",false); RegisterBool(debug); CreateToggle(debug);
            disableStandardGrab = new JSONStorableBool("Disable Standard Grab", true); RegisterBool(disableStandardGrab); CreateToggle(disableStandardGrab);
            foreach (FreeControllerV3 fc in containingAtom.freeControllers) {
                int i = Array.IndexOf(Names,fc.name);
                if (i<0) continue;
                cp[i]=fc; body[i]=GetLinkedRigidbody(fc);
                SuperController.LogMessage("[ContactFeedback] " + fc.name + " -> " + (body[i] == null ? "MISSING" : body[i].name));
            }
            foreach (Rigidbody rb in containingAtom.GetComponentsInChildren<Rigidbody>(true)) {
                if (!RigidbodyFilter(rb)) continue;
                MimicContactHandler h=rb.gameObject.AddComponent<MimicContactHandler>();
                h.owner=this; h.target=rb; handlers.Add(h);
            }
            udp=new UdpClient(); ready=true;
            SuperController.LogMessage("[ContactFeedback] Ready; UDP 228 bytes; handlers="+handlers.Count);
        } catch(Exception ex) { SuperController.LogError("[ContactFeedback] Init: "+ex); }
    }
    private Rigidbody GetLinkedRigidbody(FreeControllerV3 fc)
    {
        if (fc.followWhenOffRB != null) return fc.followWhenOffRB;
        ConfigurableJoint joint=fc.GetComponent<ConfigurableJoint>();
        return joint == null ? null : joint.connectedBody;
    }
    private static bool RigidbodyFilter(Rigidbody rb)
    {
        if(rb==null || rb.name==null) return false;
        string n=rb.name;
        return n!="AutoColliderKO" && n!="headKinematic" && n!="HeadSim" && !n.StartsWith("_") && !n.Contains("Control") && !n.Contains("Link");
    }
    private int GetVRHandSide(Collider col)
    {
        if(col==null) return -1;
        Atom atom=col.GetComponentInParent<Atom>();
        if(atom==null || atom.name!="[CameraRig]") return -1;
        HandControl hc=col.GetComponentInParent<HandControl>();
        if(hc!=null) {
            string n=hc.gameObject.name;
            if(n.Contains("Left")) return 0;
            if(n.Contains("Right")) return 1;
        }
        Transform t=col.transform;
        while(t!=null) {
            if(t.name.Contains("LeftHand") || t.name.Contains("Controller (left)")) return 0;
            if(t.name.Contains("RightHand") || t.name.Contains("Controller (right)")) return 1;
            if(t.name=="[CameraRig]") break;
            t=t.parent;
        }
        return -1;
    }
    private string PairKey(MimicContactHandler h, Collider other)
    { return h.GetInstanceID()+":"+other.GetInstanceID(); }
    private bool IsValid(int i)
    {
        return i<15 && cp[i]!=null && body[i]!=null && cp[i].currentPositionState==FreeControllerV3.PositionState.On;
    }
    private void ClearSession(int side)
    {
        sessionActive[side]=false;
        for(int i=0;i<19;i++) initialValid[side,i]=false;
    }
    private bool HasRecentContact(int side, float now)
    {
        for(int j=0;j<contacts.Count;j++) {
            Sample s=contacts[j];
            if(s.side==side && now-s.time<=ContactTimeout) return true;
        }
        return false;
    }
    private void BeginSession(int side)
    {
        ClearSession(side);
        Transform root=containingAtom.mainController==null ? null : containingAtom.mainController.transform;
        if(root==null) return;
        for(int i=0;i<19;i++) {
            if(!IsValid(i)) continue;
            initialError[side,i]=root.InverseTransformVector(body[i].position-cp[i].transform.position);
            initialValid[side,i]=true;
        }
        sessionActive[side]=true;
    }
    public void Record(MimicContactHandler h, Collision c)
    {
        if(!ready || !enabled || c.collider==null) return;
        int side=GetVRHandSide(c.collider); if(side<0) return;
        ContactPoint[] list=c.contacts; if(list.Length==0) return;
        float now=Time.realtimeSinceStartup;
        if(!sessionActive[side] || (!HasRecentContact(side,now))) BeginSession(side);
        string key=PairKey(h,c.collider);
        Sample s=null;
        for(int j=0;j<contacts.Count;j++) {
            if(contacts[j].key==key) { s=contacts[j]; break; }
        }
        if(s==null) { s=new Sample(); s.key=key; contacts.Add(s); }
        s.side=side; s.time=now;
    }
    public void Remove(MimicContactHandler h, Collision c)
    {
        if(c.collider==null) return;
        string key=PairKey(h,c.collider);
        for(int j=contacts.Count-1;j>=0;j--) {
            if(contacts[j].key==key) contacts.RemoveAt(j);
        }
        float now=Time.realtimeSinceStartup;
        for(int side=0;side<2;side++) if(!HasRecentContact(side,now)) ClearSession(side);
    }
    private void SetGrabOverride(bool on)
    {
        if(on==grabOverride) return;
        if(on) {
            grabSettings.Clear();
            foreach(FreeControllerV3 fc in containingAtom.freeControllers) {
                if(fc==null) continue;
                GrabSetting st=new GrabSetting(); st.controller=fc;
                st.position=fc.canGrabPosition; st.rotation=fc.canGrabRotation;
                grabSettings.Add(st);
                fc.canGrabPosition=false; fc.canGrabRotation=false;
            }
            grabOverride=true;
        } else {
            for(int i=0;i<grabSettings.Count;i++) {
                GrabSetting st=grabSettings[i];
                if(st.controller!=null) { st.controller.canGrabPosition=st.position; st.controller.canGrabRotation=st.rotation; }
            }
            grabSettings.Clear(); grabOverride=false;
        }
    }
    // Select at most four distinct CPs across both active contact sessions.
    // Rank by the largest change from either hand's initial error.
    private void SelectFour(bool leftActive, bool rightActive)
    {
        Array.Clear(changes,0,changes.Length);
        for(int k=0;k<4;k++) { selected[k]=-1; scores[k]=0f; }
        for(int i=0;i<19;i++) {
            if(!valid[i]) continue;
            for(int side=0;side<2;side++) {
                if(!(side==0 ? leftActive : rightActive) || !sessionActive[side] || !initialValid[side,i]) continue;
                float d=(errors[i]-initialError[side,i]).sqrMagnitude;
                if(!float.IsNaN(d) && !float.IsInfinity(d)) changes[side,i]=d;
            }
            float score=Mathf.Max(changes[0,i],changes[1,i]);
            if(score<=0f) continue;
            for(int k=0;k<4;k++) {
                if(score<=scores[k]) continue;
                for(int j=3;j>k;j--) { selected[j]=selected[j-1]; scores[j]=scores[j-1]; }
                selected[k]=i; scores[k]=score; break;
            }
        }
        // Preserve per-hand normalization, now proportional to error change.
        for(int side=0;side<2;side++) {
            float sum=0f;
            for(int k=0;k<4;k++) {
                int i=selected[k]; if(i<0) break;
                weights[side,i]=Mathf.Sqrt(changes[side,i]);
                sum+=weights[side,i];
            }
            if(sum<=0f) continue;
            for(int k=0;k<4;k++) {
                int i=selected[k]; if(i<0) break;
                weights[side,i]/=sum;
            }
        }
    }
    private void Update()
    {
        if(!ready) return;
        float now=Time.realtimeSinceStartup;
        SetGrabOverride(disableStandardGrab != null && disableStandardGrab.val);
        if(now<nextSend) return;
        nextSend=now+SendInterval;
        Array.Clear(weights,0,weights.Length); Array.Clear(values,0,57);
        int nl=0,nr=0;
        for(int j=contacts.Count-1;j>=0;j--) {
            Sample s=contacts[j];
            if(now-s.time>ContactTimeout) { contacts.RemoveAt(j); continue; }
            if(s.side==0) nl++; else nr++;
        }
        if(nl==0) ClearSession(0);
        if(nr==0) ClearSession(1);
        Transform root=containingAtom.mainController==null ? null : containingAtom.mainController.transform;
        if(root!=null && (nl>0 || nr>0)) {
            for(int i=0;i<19;i++) {
                // Slots 15..18 are duplicates in Newton sender and not independently mapped.
                valid[i]=IsValid(i);
                if(valid[i]) errors[i]=root.InverseTransformVector(body[i].position-cp[i].transform.position);
            }
            SelectFour(nl>0,nr>0);
        }
        string log="";
        if(root!=null) for(int i=0;i<19;i++) {
            float total=weights[0,i]+weights[1,i];
            if(!valid[i] || total<=0f) continue;
            Vector3 err=errors[i];
            Vector3 weighted=Vector3.zero;
            for(int side=0;side<2;side++) {
                if(weights[side,i]<=0f || !initialValid[side,i]) continue;
                Vector3 trueError=err-initialError[side,i];
                weighted+=trueError*weights[side,i];
                if(debug.val && now>=nextLog) log+=(side==0 ? "L " : "R ")+Names[i]+" initial="+initialError[side,i].magnitude.ToString("F3")+" raw="+err.magnitude.ToString("F3")+" true="+trueError.magnitude.ToString("F3")+"m; ";
            }
            weighted/=Mathf.Max(1f,total);
            values[3*i]=weighted.x;values[3*i+1]=weighted.y;values[3*i+2]=weighted.z;
        }
        Send();
        if(debug.val && now>=nextLog) {
            nextLog=now+1f;
            SuperController.LogMessage("[ContactFeedback] L="+nl+" R="+nr+" "+log);
        }
    }
    private void Send()
    {
        if(udp==null) return;
        try {
            string address=string.Format("{0}.{1}.{2}.{3}",Mathf.RoundToInt(ip[0].val),Mathf.RoundToInt(ip[1].val),Mathf.RoundToInt(ip[2].val),Mathf.RoundToInt(ip[3].val));
            int p=Mathf.RoundToInt(port.val);
            if(endpoint==null || endpoint.Address.ToString()!=address || endpoint.Port!=p) endpoint=new IPEndPoint(IPAddress.Parse(address),p);
            Buffer.BlockCopy(values,0,packet,0,228);
            udp.Send(packet,packet.Length,endpoint);
        } catch(Exception ex) { if(debug.val && Time.realtimeSinceStartup>=nextLog) SuperController.LogError("[ContactFeedback] UDP: "+ex.Message); }
    }
    private void OnDisable() { SetGrabOverride(false); contacts.Clear(); ClearSession(0); ClearSession(1); Array.Clear(values,0,57); if(ready) Send(); }
    private void OnDestroy() {
        OnDisable(); ready=false;
        for(int j=0;j<handlers.Count;j++) {
            MimicContactHandler h=handlers[j];
            if(h!=null) { h.owner=null; Destroy(h); }
        }
        handlers.Clear(); if(udp!=null) { udp.Close();udp=null; }
    }
}

public class MimicContactHandler : MonoBehaviour
{
    public ContactFeedback_mimickit owner;
    public Rigidbody target;
    void OnCollisionEnter(Collision c) { if(owner!=null) owner.Record(this,c); }
    void OnCollisionStay(Collision c) { if(owner!=null) owner.Record(this,c); }
    void OnCollisionExit(Collision c) { if(owner!=null) owner.Remove(this,c); }
}
