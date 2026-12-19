from pathlib import Path
import re
root=Path(__file__).resolve().parents[2]
src=root/'TeamCode/src/main/java/org/firstinspires/ftc/teamcode'
b=src/'subsystems/Byebye'
dest=Path(__file__).parent/'teamcode'
dest.mkdir(exist_ok=True)
def write(name,s):
    (dest/(name+'.java')).write_text(s,encoding='utf8')
for name in 'BasketAim ButtonEdge ByebyeConfig FieldLocalizer FlywheelController GoalVision IntakeMonitor PidfController PinpointOdometry ShotInterpolator TurretTracker'.split():
    code=(b/(name+'.java')).read_text(encoding='utf8')
    code=re.sub(r'import com.bylazar.*?;|@Configurable','',code)
    write(name,code)
write('turret',(src/'subsystems/turret.java').read_text(encoding='utf8'))
write('OuttakeUtil',(src/'util/OuttakeUtil.java').read_text(encoding='utf8'))
drive=(src/'subsystems/MecanumDrivePetru.java').read_text(encoding='utf8')
write('MecanumDrivePetru',drive.replace('_motor"', '_drive"'))
s=(b/'ByebyeTeleOp.java').read_text(encoding='utf8')
def cut(a,z,t=''):
    global s
    i=s.index(a);s=s[:i]+t+s[s.index(z,i):]
s=re.sub(r'^.*(import .*HubEnhancer;|List<HubEnhancer>|import com.bylazar|@Configurable).*\n','',s,flags=re.M)
s=s.replace('ByebyeTeleOp','ByebyeBee').replace('name = "Byebye"','name = "Byebye BEE"')
cut('            HubEnhancer enhanced','        }')
cut('    private void setHubLed','    private void sendTelemetry','    private void setHubLed(int rgb) {}\n\n')
cut('        spate_transfer = hardwareMap','        senzorDistantaFata =','''        fata_transfer = hardwareMap.get(DcMotor.class,"intake");
        servoManutaTransfer = hardwareMap.tryGet(Servo.class,"feeder");
        turretRequested = false;
''')
s=s.replace('"outtake"', '"launcher"').replace('"senzorDistanta"','"sensor_distance"')
s=s.replace('        spate_transfer.setPower(0);','')
cut('    private void handleServos()', '    private void applyOutputs()', '''    private void handleServos() {
        if (servoManutaTransfer != null) servoManutaTransfer.setPosition(gamepad1.b ? 1 : 0);
    }

''')
s=s.replace('UnghiServo.setPosition(positionUnghiServo);','// BEE computes the virtual hood angle.')
s=s.replace('        spate_transfer.setPower(vitezaTransferSpate);','')
cut('        telemetry.addData("Manual shooter ready','        telemetry.update();','''        telemetry.addData("BYEBYE BEE", alliance+" / "+basket.status);
        telemetry.addData("Basket deg / in", "%.1f / %.1f",basket.bearing,goalDistanceIn);
        telemetry.addData("Launcher", "%.2f / %.0f rpm",sentPower,flywheel.getMeasuredRpm());
        telemetry.addData("Intake",transferMode);
''')
write('ByebyeBee',s)

