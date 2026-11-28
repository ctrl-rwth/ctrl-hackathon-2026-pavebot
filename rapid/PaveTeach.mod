MODULE PaveTeach
    ! ======================================================================
    ! PaveTeach = DATA ONLY ("config.h"). No routines.
    ! Version Sat 28 Nov 22:15 (protocol v1: per-side limits + dz).
    ! After any change on the real robot: Save Module As -> laptop -> git commit.
    ! ======================================================================

    ! ---- The 3 main poses [ax1..ax6], taught + verified on the real robot Sat 11:31 ----
    ! P1 = hover over pallet, P2 = carry (also rest / drive pose), P3 = hover over place area.
    CONST jointtarget jHoverPick  := [[-161.79,40.51,-31.75,58.30,160.26,-32.24],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jCarry      := [[-82.17,-30.77,44.53,35.08,159.20,-56.81],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jHoverPlace := [[-87.08,20.72,46.58,7.29,109.10,-88.01],[9E9,9E9,9E9,9E9,9E9,9E9]];

    ! ---- Contact poses, taught on the real robot Sat 14:53 ----
    ! jPickTouch : suction cups on the stone on the pallet   (tool0 TCP ~ [-718.6, -345.1, -272.4])
    ! jPlaceTouch: stone set down on the bed                 (tool0 TCP ~ [ 197.4, -549.2, -443.0])
    ! The flange points straight down at both, so yaw = rotation about the flange axis.
    CONST jointtarget jPickTouch  := [[-158.12,73.62,16.25,20.39,88.28,-89.48],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jPlaceTouch := [[-73.58,87.58,24.16,17.15,65.00,-97.86],[9E9,9E9,9E9,9E9,9E9,9E9]];

    ! ---- Approach ----
    CONST num APPROACH_H := 100;    ! mm straight above the contact pose

    ! ---- Tool and payload (PLACEHOLDER masses: weigh gripper and stone) ----
    ! TCP = flange centre, mass = gripper.
    PERS tooldata tPave := [TRUE,[[0,0,0],[1,0,0,0]],[1.5,[0,0,80],[1,0,0,0],0,0,0]];
    PERS loaddata loadStone := [3.7,[0,0,190],[1,0,0,0],0,0,0];

    ! ---- Gripper timing (valve logic VAC_ON / VAC_OFF lives in PaveStages) ----
    CONST num GRIP_TIME    := 1.0;  ! s at contact for the vacuum to seal
    CONST num RELEASE_TIME := 0.5;  ! s at contact for the stone to release

    ! ---- Limits for numbers coming from Python (last safety net; Python caps are stricter) ----
    CONST num MAX_OFFS_PICK  := 150;   ! mm from the taught pick contact
    CONST num MAX_OFFS_PLACE := 400;   ! mm from the taught place contact (laying area = arm reach)
    CONST num MAX_DZ         := 100;   ! mm up/down from the taught contact height (pallet layers)
    CONST num MAX_YAW        := 90;    ! deg (stone is 180 deg symmetric)

    ! ---- Speeds ----
    ! Real robot: programmed speeds at 100 %, capped at MAX_TCP; scale with the pendant run speed.
    CONST num SPEED_PCT     := 100;
    CONST num MAX_TCP       := 250;     ! mm/s (= manual-mode limit)
    CONST num SIM_SPEED_PCT := 100;
    CONST num SIM_MAX_TCP   := 1500;
    ! Real-robot speeds [TCP mm/s, ori deg/s, ext mm/s, ext deg/s]
    CONST speeddata vTransit  := [250,60,5000,1000];
    CONST speeddata vCarry    := [150,40,5000,1000];   ! with stone
    CONST speeddata vApproach := [100,30,5000,1000];   ! hover -> approach point
    CONST speeddata vSlow     := [30,15,5000,1000];    ! last APPROACH_H mm onto stone / bed
    CONST speeddata vLift     := [100,30,5000,1000];
    ! Sim speeds (virtual controller only, picked by InitArm)
    CONST speeddata vSimTransit  := [1500,500,5000,1000];
    CONST speeddata vSimCarry    := [1000,500,5000,1000];
    CONST speeddata vSimApproach := [800,500,5000,1000];
    CONST speeddata vSimSlow     := [200,500,5000,1000];
    CONST speeddata vSimLift     := [800,500,5000,1000];
ENDMODULE
