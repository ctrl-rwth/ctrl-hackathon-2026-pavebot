MODULE PaveServer
    ! ======================================================================
    ! PaveServer = main loop only ("main.c").
    ! Listens on port 1025, receives one command, passes it to HandleCmd
    ! (PaveStages.mod), sends the reply + newline, repeats.
    ! Debug commands handled here: PING, POS. Replies use ';' (protocol v1, docs/protocol.md).
    ! Start: PP to Routine PaveMain -> Play, THEN start Python (server must run first).
    ! (Named PaveMain, not main: the shared controller already has a main in Wizard.)
    ! ======================================================================

    CONST num PORT := 1025;
    VAR socketdev server;
    VAR socketdev client;

    PROC PaveMain()
        VAR string cmd;
        VAR string reply;
        VAR string p{4};
        VAR num n;

        InitArm;
        ServerStart;
        WHILE TRUE DO
            SocketReceive client \Str:=cmd \Time:=WAIT_MAX;
            Split cmd, p, n;
            IF n = 0 THEN
                reply := "EMPTY;1";
            ELSEIF p{1} = "PING" THEN
                reply := "PING;0";
            ELSEIF p{1} = "POS" THEN
                reply := PosString();
            ELSE
                HandleCmd cmd, reply;
            ENDIF
            SocketSend client \Str:=reply + "\0A";
        ENDWHILE
    ERROR
        IF ERRNO = ERR_SOCK_CLOSED THEN
            ! Python disconnected: wait for the next client, then continue
            TPWrite "PaveServer: client left, waiting";
            SocketClose client;
            SocketAccept server, client \Time:=WAIT_MAX;
            TPWrite "PaveServer: client connected";
            RETRY;
        ELSE
            RAISE;     ! any other error: stop the program
        ENDIF
    ENDPROC

    PROC ServerStart()
        VAR string ip;
        ! RobOS() = TRUE on the real controller, FALSE on the virtual one
        IF RobOS() THEN
            ip := "192.168.125.1";      ! MGMT port
        ELSE
            ip := "127.0.0.1";          ! virtual controller on this PC
        ENDIF
        SocketClose server;
        SocketClose client;
        SocketCreate server;
        SocketBind server, ip, PORT;
        SocketListen server;
        TPWrite "PaveServer: waiting on " + ip;
        SocketAccept server, client \Time:=WAIT_MAX;
        TPWrite "PaveServer: client connected";
    ENDPROC

    FUNC string PosString()
        VAR robtarget p;
        p := CRobT(\Tool:=tPave \WObj:=wobj0);
        RETURN "POS;0;" + NumToStr(p.trans.x, 1) + ";" + NumToStr(p.trans.y, 1) + ";" + NumToStr(p.trans.z, 1);
    ENDFUNC
ENDMODULE
