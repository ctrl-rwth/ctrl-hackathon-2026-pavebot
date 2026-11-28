MODULE PaveVerify
    ! Slow run through the 3 verified poses (read off the FlexPendant, Sat 28 Nov 11:31).
    ! Standalone: tool0 only, names start with jv, so nothing clashes with other modules.
    ! No Stop instructions: in Manual you halt by releasing the enabling device.
    ! Path: P1 -> P2 -> P3 -> P2 -> P1, so it ends where it starts and can be re-run
    ! without an untested direct P3 -> P1 move.

    CONST jointtarget jvP1 := [[-161.79,40.51,-31.75,58.30,160.26,-32.24],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jvP2 := [[-82.17,-30.77,44.53,35.08,159.20,-56.81],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jvP3 := [[-87.08,20.72,46.58,7.29,109.10,-88.01],[9E9,9E9,9E9,9E9,9E9,9E9]];

    CONST speeddata vVerify := [50,10,5000,1000];   ! 50 mm/s, 10 deg/s, then x override

    PROC VerifyPoses()
        VelSet 100, 100;          ! hard cap: TCP never above 100 mm/s
        ConfJ \On;
        TPWrite "Verify: -> P1";
        MoveAbsJ jvP1, vVerify, fine, tool0;
        TPWrite "Verify: -> P2";
        MoveAbsJ jvP2, vVerify, fine, tool0;
        TPWrite "Verify: -> P3";
        MoveAbsJ jvP3, vVerify, fine, tool0;
        TPWrite "Verify: -> P2";
        MoveAbsJ jvP2, vVerify, fine, tool0;
        TPWrite "Verify: -> P1";
        MoveAbsJ jvP1, vVerify, fine, tool0;
        TPWrite "Verify: done";
    ENDPROC
ENDMODULE
