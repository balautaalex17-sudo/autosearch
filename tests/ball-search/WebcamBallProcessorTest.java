import org.firstinspires.ftc.teamcode.Auto.WebcamBallProcessor;
import org.firstinspires.ftc.teamcode.Auto.BallSearchController;
import org.firstinspires.ftc.teamcode.Auto.BallSearchController.Target;
import java.util.*;

/** Tests the real pixel adapter against FTC SDK JARs. Native Android segmentation is not run. */
public class WebcamBallProcessorTest {
    static int checks;
    static void check(boolean value, String message) {
        checks++; if (!value) throw new AssertionError(message);
    }
    static void near(double a, double b, String message) {
        check(Math.abs(a-b)<1e-9, message);
    }
    static Target target(double x, double y, double r, double area) {
        return WebcamBallProcessor.targetFromCircle(x,y,r,area,320,240);
    }
    public static void main(String[] args) {
        for (double area : new double[]{50, 450, 900, 2400, 20000}) {
            Target t=target(160,120,12,area);
            check(t!=null,"inclusive original sample area bounds");
            near(t.areaPixels,area,"raw contour area unchanged");
            near(t.centerX,160,"raw center x unchanged");
            near(t.centerY,120,"raw center y unchanged");
            near(t.radiusPixels,12,"raw circle radius unchanged");
            near(t.horizontalError,0,"centered circle has no turn error");
        }
        near(target(200,120,12,900).horizontalError,.25,"positive pixel x points right");
        near(target(120,120,12,900).horizontalError,-.25,"negative pixel x points left");
        near(target(160,150,12,900).verticalError,.25,"positive pixel y points down");
        for (double[] b : new double[][]{
            {Double.NaN,120,12,900},{160,Double.NaN,12,900},{-1,120,12,900},
            {320,120,12,900},{160,240,12,900},{160,-1,12,900},
            {160,120,0,900},{160,120,-1,900},{160,120,Double.NaN,900},
            {160,120,Double.POSITIVE_INFINITY,900},{160,120,12,49},
            {160,120,12,20001},{160,120,12,Double.NaN},{160,120,12,Double.POSITIVE_INFINITY}})
            check(target(b[0],b[1],b[2],b[3])==null,"invalid raw circle rejected");
        check(WebcamBallProcessor.targetFromCircle(160,120,12,900,0,240)==null,"zero width rejected");
        check(WebcamBallProcessor.targetFromCircle(160,120,12,900,320,0)==null,"zero height rejected");
        // The detector retains these circles, just as the original sample does.
        for (double[] p : new double[][]{{50,120},{270,120},{160,40},{160,200}}) {
            Target t=target(p[0],p[1],15,450);
            check(t!=null,"ROI edge circle retained in detector results");
            check(Double.isNaN(BallSearchController.measureStopArea(Collections.singletonList(t),1)),
                    "incomplete circle unsuitable for measured stop calibration");
        }
        Target normal=target(160,120,20,1234);
        near(BallSearchController.measureStopArea(Collections.singletonList(normal),.08),1234,
                "calibration takes raw area directly from webcam adapter");
        System.out.println("PASS: "+checks+" raw webcam pixel and calibration checks against FTC SDK APIs");
    }
}
