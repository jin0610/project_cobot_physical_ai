/* 1. User Input Config */
/*
var XYDist = 542;       // Base부터 플랜지(j6 끝)까지의 거리
var ZDist = 210;        // 플랜지(j6 끝, 그리퍼 다는 면) 높이
var UpDist = 110;       // 그리퍼
var startJ1 = 0;        // 초기 J1 위치
var joint1move = 70;    // j1 움직이는 각도
var J6 = 0;             // 그리퍼 조정
var toolLen = 145;     // 플랜지에서 그리퍼 끝까지 길이. 그리퍼가 없으면 0
var minTipZ = 0;       // 그리퍼 끝이 내려가도 되는 가장 낮은 높이
*/
/* 2. Static Config */
var vel = 50;
var acc = 100;
var minXY = 250;
var maxXY = 750;
var refJoint = [0,-107.28,-118.35,-44.37,90,0];
var homeShape = [0,-90,-90,-90,90,0];
var initAlready = false;
var isAlways = false;

/* 3. Function */
function go(pos){
    moveJoint(pos, vel, acc, {"precisely":true}, function() {});
}

function grip(n, value){
    setGeneralDigitalOutput(n, value);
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
    var point = convertPoseToJoint('tcp', pose, refPos);
    return point;
}

function beforeStart(){
  if(initAlready && !isAlways) return;
  /* $(BEFORE_END) */
	
	initAlready = true;
	isAlways = false;
}

/* 4. TCP */
setToolCenterPoint({"x":0,"y":0,"z":toolLen,"rx":180,"ry":0,"rz":-90});
setPayload(0.92, {"x":0,"y":0,"z":70});

/* 5. Calculate Position */
var ref = convertJointToPose('tcp', refJoint);
var YOffset = ref.y;   // HCR 팔은 정중앙이 아닌 옆으로 살짝 비켜 붙어 있어 보정 필요
var XOffset = root(XYDist * XYDist - YOffset * YOffset);

var b0 = calPos(ZDist, refJoint);
var c0 = calPos(ZDist + UpDist, b0);

var canMove = true;
if (XYDist < minXY || XYDist > maxXY) {
  canMove = false;
}
if (ZDist - toolLen < minTipZ) {
  canMove = false;
}
if (b0 == null || c0 == null) {
  canMove = false;
}

var initPos = setJ(homeShape, startJ1, J6);
var p1 = setJ(b0, startJ1, J6);
var p1Up = setJ(c0, startJ1, J6);
var p2 = setJ(b0, startJ1 + joint1move, J6);
var p2Up = setJ(c0, startJ1 + joint1move, J6);

/* 6. Move */
var initLoop = true;
do{
    if (!canMove) {
        break;
    }

    beforeStart();

    /* Gripper Open */
    // grip(0, 1);
    // sleep(200);
    // grip(0, 0);

    go(initPos);

    go(p1Up);
    go(p1);
    
    while(true){

        /* Pick */
        /* Gripper Close */
        // grip(1, 1);
        // sleep(200);
        // grip(1, 0);
        // sleep(1000);

        /* Point1 Up */
        go(p1Up);

        /* Move Point1 -> Point2 */
        go(p2Up);

        /* Point2 Down*/
        go(p2);

        /* Gripper Open */
        // grip(0, 1);
        // sleep(200);
        // grip(0, 0);
        // sleep(1000);

        /* Pick Again*/
        // grip(1, 1);
        // sleep(200);
        // grip(1, 0);
        // sleep(1000);

        /* Point2 Up */
        go(p2Up);

        /* Move Point2 -> Point1 */
        go(p1Up);

        /* Point1 Down*/
        go(p1);

        // grip(0, 1);
        // sleep(200);
        // grip(0, 0);
        // sleep(1000);
    }

    if(initLoop) initLoop = false;
}while(getProgramRepeatFlag());
sleep(100);
