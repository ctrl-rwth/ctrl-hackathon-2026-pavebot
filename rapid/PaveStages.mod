MODULE PaveStages
    ! ======================================================================
    ! PaveStages = stage routines + command parser ("driver.c").
    ! Uses data from PaveTeach.mod. Knows nothing about sockets or Python.
    ! 5 positions: HoverPick (P1) -> Pick -> Carry (P2) -> HoverPlace (P3) -> Place
    ! Every stage ends with the arm standing still, then sets status:
    !   0 = done, 1 = rejected (bad / out-of-limit input), 9 = unknown command
    ! Protocol v1 (docs/protocol.md): fields separated by ';' (',' also accepted),
    !   PICK;dx;dy;dz;yaw  PLACE;dx;dy;dz;yaw  (mm, mm, mm, deg) relative to the taught contacts,
    !   legacy PICK;dx;dy;yaw (dz = 0), HOVERPICK, CARRY/HOME, HOVERPLACE, REF, NONE.
    ! Fixed poses: MoveAbsJ to taught joint values (no config surprises).
    ! Pick/Place: taught contact pose + offset (dx, dy) along base x/y + yaw about the flange axis.
    ! Pick: vacuum on at the approach point, then down. Place: down, vacuum off.
    ! ======================================================================

    ! Gripper: vacuum valve on ABB_Scalable_IO_0_DO1 (inverted, see VAC_ON / VAC_OFF below).
    ! In sim this signal must exist as a simulated DO, otherwise the module will not load.
    CONST string SEP := ";, \0D\0A";         ! separators: semicolon, comma, space, CR, LF

    ! Vacuum valve on ABB_Scalable_IO_0_DO1 is INVERTED (tested Sat 19:28):
    !   DO1 = 0 -> vacuum ON,  DO1 = 1 -> vacuum OFF
    CONST dionum VAC_ON  := 0;
    CONST dionum VAC_OFF := 1;

    ! Active speeds: set by InitArm (real-robot values or sim values)
    VAR speeddata spTransit;
    VAR speeddata spCarry;
    VAR speeddata spApproach;
    VAR speeddata spSlow;
    VAR speeddata spLift;

    ! ---------- Setup: call once before any stage ----------
    PROC InitArm()
        TPWrite "InitArm: PaveStages version Sat 22:15 (protocol v1)";
        IF RobOS() THEN
            VelSet SPEED_PCT, MAX_TCP;          ! real robot
            spTransit := vTransit;
            spCarry := vCarry;
            spApproach := vApproach;
            spSlow := vSlow;
            spLift := vLift;
        ELSE
            VelSet SIM_SPEED_PCT, SIM_MAX_TCP;  ! virtual controller: fast
            spTransit := vSimTransit;
            spCarry := vSimCarry;
            spApproach := vSimApproach;
            spSlow := vSimSlow;
            spLift := vSimLift;
        ENDIF
        ConfJ \On;
        ConfL \On;
        GripLoad load0;
        SetDO ABB_Scalable_IO_0_DO1, VAC_OFF;   ! start with the vacuum off
    ENDPROC

    ! ---------- Fixed stages (the 3 main poses) ----------
    PROC HoverPick(INOUT num status)
        MoveAbsJ jHoverPick, spTransit, fine, tPave;
        WaitRob \InPos;
        status := 0;
    ENDPROC

    PROC Carry(INOUT num status)
        MoveAbsJ jCarry, spCarry, fine, tPave;
        WaitRob \InPos;
        status := 0;
    ENDPROC

    PROC HoverPlace(INOUT num status)
        MoveAbsJ jHoverPlace, spTransit, fine, tPave;
        WaitRob \InPos;
        status := 0;
    ENDPROC

    ! ---------- Variable stages ----------
    ! Pick / Place: go to the TAUGHT contact pose (+ optional dx, dy, dz, yaw),
    ! vacuum via Grip (VAC_ON / VAC_OFF), fixed wait times, lift, back to hover.
    ! dx, dy, dz: mm along base x/y/z; yaw: deg about the flange axis. 0,0,0,0 = exactly the taught pose.
    ! Start: at jHoverPick. End: at jHoverPick with the stone.
    PROC Pick(num dx, num dy, num dz, num yaw, INOUT num status)
        VAR robtarget pTouch;
        VAR robtarget pAbove;
        status := 1;
        IF NOT PaveInLimits(dx, dy, dz, yaw, MAX_OFFS_PICK) THEN
            TPWrite "Pick rejected: dx/dy/dz/yaw out of limits";
            RETURN;
        ENDIF
        pTouch := RelTool(Offs(CalcRobT(jPickTouch, tPave \WObj:=wobj0), dx, dy, dz), 0, 0, 0 \Rz:=yaw);
        pAbove := Offs(pTouch, 0, 0, APPROACH_H);
        ConfJ \Off;
        ConfL \Off;
        MoveJ pAbove, spApproach, fine, tPave;
        Grip TRUE;                                      ! vacuum on BEFORE the descent
        IF dx = 0 AND dy = 0 AND dz = 0 AND yaw = 0 THEN
            MoveAbsJ jPickTouch, spSlow, fine, tPave;   ! exactly the taught pose
        ELSE
            MoveL pTouch, spSlow, fine, tPave;
        ENDIF
        WaitTime GRIP_TIME;                             ! vacuum seals on the stone
        GripLoad loadStone;
        MoveL pAbove, spLift, fine, tPave;
        ConfJ \On;
        ConfL \On;
        MoveAbsJ jHoverPick, spCarry, fine, tPave;
        WaitRob \InPos;
        status := 0;
    ENDPROC

    ! Start: at jHoverPlace with the stone. End: at jHoverPlace, empty.
    PROC Place(num dx, num dy, num dz, num yaw, INOUT num status)
        VAR robtarget pTouch;
        VAR robtarget pAbove;
        status := 1;
        IF NOT PaveInLimits(dx, dy, dz, yaw, MAX_OFFS_PLACE) THEN
            TPWrite "Place rejected: dx/dy/dz/yaw out of limits";
            RETURN;
        ENDIF
        pTouch := RelTool(Offs(CalcRobT(jPlaceTouch, tPave \WObj:=wobj0), dx, dy, dz), 0, 0, 0 \Rz:=yaw);
        pAbove := Offs(pTouch, 0, 0, APPROACH_H);
        ConfJ \Off;
        ConfL \Off;
        MoveJ pAbove, spApproach, fine, tPave;
        IF dx = 0 AND dy = 0 AND dz = 0 AND yaw = 0 THEN
            MoveAbsJ jPlaceTouch, spSlow, fine, tPave;  ! exactly the taught pose
        ELSE
            MoveL pTouch, spSlow, fine, tPave;
        ENDIF
        Grip FALSE;
        WaitTime RELEASE_TIME;                          ! stone releases
        GripLoad load0;
        MoveL pAbove, spLift, fine, tPave;
        ConfJ \On;
        ConfL \On;
        MoveAbsJ jHoverPlace, spTransit, fine, tPave;
        WaitRob \InPos;
        status := 0;
    ENDPROC

    ! ---------- Helpers ----------
    ! Vacuum on/off. Valve is inverted: see VAC_ON / VAC_OFF at the top.
    PROC Grip(bool close)
        IF close THEN
            SetDO ABB_Scalable_IO_0_DO1, VAC_ON;
        ELSE
            SetDO ABB_Scalable_IO_0_DO1, VAC_OFF;
        ENDIF
    ENDPROC

    FUNC bool PaveInLimits(num dx, num dy, num dz, num yaw, num maxOffs)
        RETURN Abs(dx) <= maxOffs AND Abs(dy) <= maxOffs AND Abs(dz) <= MAX_DZ AND Abs(yaw) <= MAX_YAW;
    ENDFUNC

    ! Taught contact positions (flange, base frame): "px;py;pz;qx;qy;qz" for the REF command
    FUNC string RefString()
        VAR robtarget pk;
        VAR robtarget pl;
        pk := CalcRobT(jPickTouch, tPave \WObj:=wobj0);
        pl := CalcRobT(jPlaceTouch, tPave \WObj:=wobj0);
        RETURN NumToStr(pk.trans.x, 1) + ";" + NumToStr(pk.trans.y, 1) + ";" + NumToStr(pk.trans.z, 1) + ";"
            + NumToStr(pl.trans.x, 1) + ";" + NumToStr(pl.trans.y, 1) + ";" + NumToStr(pl.trans.z, 1);
    ENDFUNC

    ! Split "PICK,20,-10,90" into words (up to Dim(parts) words)
    PROC Split(string s, INOUT string parts{*}, INOUT num n)
        VAR num start := 1;
        VAR num sp;
        n := 0;
        WHILE start <= StrLen(s) AND n < Dim(parts, 1) DO
            sp := StrFind(s, start, SEP);     ! StrLen(s)+1 if no separator left
            IF sp > start THEN
                n := n + 1;
                parts{n} := StrPart(s, start, sp - start);
            ENDIF
            start := sp + 1;
        ENDWHILE
    ENDPROC

    ! ---------- Command parser: string in, reply string out ----------
    ! HOVERPICK | CARRY (or HOME) | HOVERPLACE | PICK;dx;dy;dz;yaw | PLACE;dx;dy;dz;yaw | REF | NONE
    ! Legacy PICK;dx;dy;yaw / PLACE;dx;dy;yaw (3 numbers) = dz 0.
    ! Reply: "<CMD>;<status>", e.g. "PICK;0".  REF: "REF;0;px;py;pz;qx;qy;qz"
    PROC HandleCmd(string cmd, INOUT string reply)
        VAR string p{8};
        VAR num n;
        VAR num a{4};
        VAR num status := 9;
        VAR bool ok := FALSE;

        Split cmd, p, n;
        IF n = 0 THEN
            reply := "EMPTY;1";
            RETURN;
        ENDIF

        IF p{1} = "HOVERPICK" THEN
            HoverPick status;
        ELSEIF p{1} = "CARRY" OR p{1} = "HOME" THEN
            Carry status;                       ! HOME = carry pose for now
        ELSEIF p{1} = "HOVERPLACE" THEN
            HoverPlace status;
        ELSEIF p{1} = "PICK" OR p{1} = "PLACE" THEN
            IF n = 4 THEN
                ! legacy: dx;dy;yaw
                IF StrToVal(p{2}, a{1}) AND StrToVal(p{3}, a{2}) AND StrToVal(p{4}, a{4}) THEN
                    a{3} := 0;
                    ok := TRUE;
                ENDIF
            ELSEIF n = 5 THEN
                ! v1: dx;dy;dz;yaw
                IF StrToVal(p{2}, a{1}) AND StrToVal(p{3}, a{2}) AND StrToVal(p{4}, a{3}) AND StrToVal(p{5}, a{4}) THEN
                    ok := TRUE;
                ENDIF
            ENDIF
            IF ok THEN
                IF p{1} = "PICK" THEN
                    Pick a{1}, a{2}, a{3}, a{4}, status;
                ELSE
                    Place a{1}, a{2}, a{3}, a{4}, status;
                ENDIF
            ELSE
                status := 1;
            ENDIF
        ELSEIF p{1} = "REF" THEN
            reply := "REF;0;" + RefString();
            RETURN;
        ELSEIF p{1} = "NONE" THEN
            status := 0;                        ! nothing found: no motion
        ENDIF

        reply := p{1} + ";" + NumToStr(status, 0);
    ENDPROC

    ! ---------- Test callers (PP to Routine, no Python needed) ----------

    ! Test 0: vacuum through OUR code path (InitArm + Grip), NO motion.
    PROC TestGrip()
        InitArm;
        TPWrite "TestGrip: vacuum ON for 3 s";
        Grip TRUE;
        WaitTime 3;
        Grip FALSE;
        TPWrite "TestGrip: done";
    ENDPROC

    ! Test 1: the 3 main poses only, no descents, no gripper.
    PROC TestHovers()
        VAR num st;
        InitArm;
        Carry st;                 TPWrite "Carry " \Num:=st;
        HoverPick st;             TPWrite "HoverPick " \Num:=st;
        Carry st;                 TPWrite "Carry " \Num:=st;
        HoverPlace st;            TPWrite "HoverPlace " \Num:=st;
        Carry st;                 TPWrite "Carry (end) " \Num:=st;
    ENDPROC

    ! Test 2: all 5 positions, one full cycle at the hover centres (offsets 0, yaw 0).
    ! Edit the Pick/Place numbers to try other offsets and yaws.
    PROC TestFive()
        VAR num st;
        InitArm;
        Carry st;                 TPWrite "Carry (start) " \Num:=st;
        HoverPick st;             TPWrite "HoverPick " \Num:=st;
        Pick 0, 0, 0, 0, st;      TPWrite "Pick " \Num:=st;
        IF st <> 0 THEN
            TPWrite "TestFive: PICK FAILED, stopping (see the line above)";
            Stop;
        ENDIF
        Carry st;                 TPWrite "Carry " \Num:=st;
        HoverPlace st;            TPWrite "HoverPlace " \Num:=st;
        Place 0, 0, 0, 0, st;     TPWrite "Place " \Num:=st;
        IF st <> 0 THEN
            TPWrite "TestFive: PLACE FAILED, stopping (see the line above)";
            Stop;
        ENDIF
        Carry st;                 TPWrite "Carry (end) " \Num:=st;
        Pick 4000, 0, 0, 0, st;   TPWrite "Pick(garbage), expect 1: " \Num:=st;
    ENDPROC

    ! FINAL RUN: one clean pick + place cycle for the demo / video, with cycle time.
    ! Same stages as TestFive, but no garbage test, stops on any failure, prints s/stone.
    PROC FinalRun()
        VAR num st;
        VAR clock cyc;
        VAR num t;
        InitArm;
        TPWrite "FinalRun: start";
        Carry st;
        ClkReset cyc;
        ClkStart cyc;
        HoverPick st;
        Pick 0, 0, 0, 0, st;
        IF st <> 0 THEN
            TPWrite "FinalRun: PICK FAILED";
            Stop;
        ENDIF
        Carry st;
        HoverPlace st;
        Place 0, 0, 0, 0, st;
        IF st <> 0 THEN
            TPWrite "FinalRun: PLACE FAILED";
            Stop;
        ENDIF
        Carry st;
        ClkStop cyc;
        t := ClkRead(cyc);
        TPWrite "FinalRun: done, cycle time [s] = " \Num:=t;
    ENDPROC

    ! Test 3: the same strings Python will send (protocol v1 + one legacy line)
    PROC TestDispatcher()
        VAR string r;
        InitArm;
        HandleCmd "REF", r;                 TPWrite r;
        HandleCmd "CARRY", r;               TPWrite r;
        HandleCmd "HOVERPICK", r;           TPWrite r;
        HandleCmd "PICK;20;-10;0;30", r;    TPWrite r;
        HandleCmd "CARRY", r;               TPWrite r;
        HandleCmd "HOVERPLACE", r;          TPWrite r;
        HandleCmd "PLACE,0,0,0", r;         TPWrite r;   ! legacy 3 numbers, expect PLACE;0
        HandleCmd "CARRY", r;               TPWrite r;
        HandleCmd "NONE", r;                TPWrite r;   ! expect NONE;0
        HandleCmd "PICK;abc;0;0;0", r;      TPWrite r;   ! expect PICK;1
        HandleCmd "FLY", r;                 TPWrite r;   ! expect FLY;9
    ENDPROC
ENDMODULE
