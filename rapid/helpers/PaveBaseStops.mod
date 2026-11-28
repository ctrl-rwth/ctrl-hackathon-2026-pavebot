MODULE PaveBaseStops
    ! Test run: the three base poses, stopping at each one.
    ! Standalone: own joint values (same as PaveTeach P1/P2/P3), tool0, no other module needed.
    ! Path: P2 carry -> P1 pick hover -> P2 -> P3 place hover -> P2 (always via carry, as in production).
    ! Run: Manual, run speed 25 %, PP to Routine BaseStops, hold the enabling device, Start.
    !      At every stop: check the pose, then Start again.

    CONST jointtarget jbsP1 := [[-161.79,40.51,-31.75,58.30,160.26,-32.24],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jbsP2 := [[-82.17,-30.77,44.53,35.08,159.20,-56.81],[9E9,9E9,9E9,9E9,9E9,9E9]];
    CONST jointtarget jbsP3 := [[-87.08,20.72,46.58,7.29,109.10,-88.01],[9E9,9E9,9E9,9E9,9E9,9E9]];

    CONST speeddata vbs := [150,30,5000,1000];

    PROC BaseStops()
        VelSet 100, 250;
        ConfJ \On;
        TPWrite "BaseStops: -> P2 carry";
        MoveAbsJ jbsP2, vbs, fine, tool0;
        TPWrite "BaseStops: at P2 carry. Start to continue.";
        Stop;
        TPWrite "BaseStops: -> P1 pick hover";
        MoveAbsJ jbsP1, vbs, fine, tool0;
        TPWrite "BaseStops: at P1 pick hover. Start to continue.";
        Stop;
        TPWrite "BaseStops: -> P2 carry";
        MoveAbsJ jbsP2, vbs, fine, tool0;
        TPWrite "BaseStops: at P2 carry. Start to continue.";
        Stop;
        TPWrite "BaseStops: -> P3 place hover";
        MoveAbsJ jbsP3, vbs, fine, tool0;
        TPWrite "BaseStops: at P3 place hover. Start to continue.";
        Stop;
        TPWrite "BaseStops: -> P2 carry (end)";
        MoveAbsJ jbsP2, vbs, fine, tool0;
        TPWrite "BaseStops: done";
    ENDPROC
ENDMODULE
