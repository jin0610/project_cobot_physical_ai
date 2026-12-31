/* 높이 확인용: Point1(B) 최저 지점까지 내려가서 그대로 끝난다 */
var XYDist = 542;
var ZDist = 210;       // 플랜지(그리퍼 다는 면) 높이
var UpDist = 110;
var startJ1 = 0;
var J6 = 0;
var toolLen = 145;     // 플랜지에서 그리퍼 끝까지 길이. 그리퍼가 없으면 0
var minTipZ = 0;       // 그리퍼 끝이 내려가도 되는 가장 낮은 높이

var vel = 20;
var acc = 50;
var refJoint = [0,-107.28,-118.35,-44.37,90,0];
var homeShape = [0,-90,-90,-90,90,0];

function go(pos){
    moveJoint(pos, vel, acc, {"precisely":true}, function() {});
}

function setJ(pos, j1, j6){
    return [j1, pos[1], pos[2], pos[3], pos[4], j6];
}

function root(value){
    var r = value;
    var i;
    if (value <= 0){
        return 0;
    }
    for (i = 0; i < 40; i++) {
        r = (r + value / r) / 2;
    }
    return r;
}

function calPos(z, refPos){
    var pose = createPose(XOffset, YOffset, z - toolLen, ref.rx, ref.ry, ref.rz);
    return convertPoseToJoint('tcp', pose, refPos);
}

setToolCenterPoint({"x":0,"y":0,"z":toolLen,"rx":180,"ry":0,"rz":-90});
setPayload(0.92, {"x":0,"y":0,"z":70});

var ref = convertJointToPose('tcp', refJoint);
var YOffset = ref.y;
var XOffset = root(XYDist * XYDist - YOffset * YOffset);

var b0 = null;
var c0 = null;
if (XYDist >= 250 && XYDist <= 750 && ZDist - toolLen >= minTipZ) {
    b0 = calPos(ZDist, refJoint);
}
if (b0 != null) {
    c0 = calPos(ZDist + UpDist, b0);
}

if (b0 != null && c0 != null) {
    go(setJ(homeShape, startJ1, J6));
    go(setJ(c0, startJ1, J6));
    go(setJ(b0, startJ1, J6));
}
