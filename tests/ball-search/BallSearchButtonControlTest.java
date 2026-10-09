import org.firstinspires.ftc.teamcode.Auto.BallSearchButtonControl;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallFrame.Frame;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController.Command;
import org.firstinspires.ftc.teamcode.Auto.LimelightBallSearchController.Settings;

public final class BallSearchButtonControlTest {
    private static int checks;
    public static void main(String[] args) {
        Settings settings = new Settings(); settings.stopAreaPercent = 2;
        BallSearchButtonControl control = new BallSearchButtonControl(settings);
        Frame centered = new Frame(true,true,0,0,1,"fixture");
        Frame empty = new Frame(true,false,0,0,0,"fixture");
        check(control.update(100,false,centered)==null,"release selects manual");
        check(control.getController()==null,"manual discards controller");
        Command first=control.update(100,true,centered);
        zero(first,"new press waits for alignment");
        check(control.update(100.16,true,centered).forward>0,"hold approaches");
        check(control.update(100.2,false,centered)==null,"release immediately selects joystick");
        check(control.getController()==null,"release clears attempt");
        zero(control.update(200,true,centered),"manual time does not consume attempt budget");
        check(control.update(200.16,true,centered).forward>0,"new press realigns and approaches");
        zero(control.update(228,true,centered),"28 seconds measured from press");
        check(control.getController().getState()==LimelightBallSearchController.State.STOPPED,"timeout latched");
        zero(control.update(229,true,centered),"held timeout cannot restart");
        check(control.update(230,false,centered)==null,"release after timeout");
        Command scan=control.update(300,true,empty);
        check(scan.forward==0 && scan.turn>0,"new press starts fresh scan");
        zero(control.update(312,true,empty),"scan time limit");
        check(control.update(313,false,centered)==null,"scan stop returns to manual");
        zero(control.update(400,true,new Frame(true,true,0,0,2,"fixture")),"already near stops immediately");
        zero(control.update(400.16,true,new Frame(true,true,0,0,2,"fixture")),"already near arrives without forward");
        check(control.getController().getState()==LimelightBallSearchController.State.ARRIVED,"arrival latched");
        zero(control.update(401,true,centered),"arrival remains stopped");
        check(control.update(402,false,centered)==null,"arrival releases to manual");
        System.out.println("PASS: "+checks+" Limelight LB takeover, release, restart and attempt-clock checks.");
    }
    private static void zero(Command command,String label){check(command!=null && command.forward==0 && command.turn==0,label);}
    private static void check(boolean valid,String label){if(!valid)throw new AssertionError(label);checks++;}
}
