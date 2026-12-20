package frc.robot;

import edu.wpi.first.wpilibj.Compressor;
import edu.wpi.first.wpilibj.PneumaticsModuleType;
import edu.wpi.first.wpilibj.DoubleSolenoid;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;

public class Robot extends TimedRobot {

    private Compressor compressor = new Compressor(PneumaticsModuleType.CTREPCM);
    private DoubleSolenoid doubleSolenoid = new DoubleSolenoid(PneumaticsModuleType.CTREPCM, 0, 1);
    private final InterpolatingDoubleTreeMap muscleTable = new InterpolatingDoubleTreeMap();
    private XboxController controller = new XboxController(0); // 假設使用 USB Port 0 的 Xbox 控制器
    private Timer stateTimer = new Timer();
    private double targetFillTime = 0.0;
    private double targetLength = 0.0;

    // ===== 氣壓控制參數 (依實際硬體與實測秒數微調) =====
    private static final double SUPPLY_PRESSURE_PSI   = 44.0; // 調壓閥鎖定的供氣壓力上限 (psi)
    private static final double FULL_INFLATE_TIME_SEC = 1.5;  // 0 psi 充至 40 psi (25mm) 實測秒數
    private static final double FULL_EXHAUST_TIME_SEC = 0.2;  // 完全排氣歸零所需秒數

    private static final DoubleSolenoid.Value INFLATE_VALUE = DoubleSolenoid.Value.kForward;
    private static final DoubleSolenoid.Value EXHAUST_VALUE = DoubleSolenoid.Value.kReverse;
    private static final DoubleSolenoid.Value HOLD_VALUE    = DoubleSolenoid.Value.kOff;
    private enum AutoState {
        IDLE,       // 手動控制或保壓待機（不干涉原有 A/B/X 操作）
        EXHAUSTING, // 自動控制階段 1：先排氣歸零
        INFLATING   // 自動控制階段 2：計時充氣至目標氣壓
    }
    private AutoState autoState = AutoState.IDLE;
    private static final String CUSTOM_LENGTH_KEY = "CustomLength_mm";
    

    @Override
    public void robotInit() {
        muscleTable.put(0.0,  20.7);
        muscleTable.put(7.0, 24.0);
        muscleTable.put(11.0, 25.5);
        muscleTable.put(21.0, 30.0);
        muscleTable.put(24.0, 32.0);
        muscleTable.put(25.0, 33.0);
        muscleTable.put(28.0, 35.0);
        muscleTable.put(29.0, 36.0);
        muscleTable.put(31.5, 37.0);
        muscleTable.put(32.5, 38.0);
        muscleTable.put(34.0, 38.5);
        muscleTable.put(35.5, 40.0);
        muscleTable.put(37.5, 42.0);
        muscleTable.put(40.0, 44.0);
        SmartDashboard.setDefaultNumber(CUSTOM_LENGTH_KEY, 15.0);
    }

    /**
     * 新增：啟動「先排氣歸零 -> 計時進氣」的自動氣壓控制
     */
    private void startAutoPressureControl(double lengthMm) {
        targetLength = MathUtil.clamp(lengthMm, 0.0, 44.0);

        if (targetLength <= 0.5) {
            targetFillTime = 0.0; // 目標為 0mm，只做排氣歸零
        } else {
            double targetPsi = muscleTable.get(targetLength);// 查表取得目標氣壓 (psi)
            double pressureRatio = MathUtil.clamp(targetPsi / SUPPLY_PRESSURE_PSI, 0.0, 1.0);// 計算目標氣壓與供氣壓力的比例
            targetFillTime = pressureRatio * FULL_INFLATE_TIME_SEC;
        }

        autoState = AutoState.EXHAUSTING;
        stateTimer.restart();
    }

    /**
     * 新增：每 20ms 更新自動進排氣計時狀態（處於 IDLE 時完全不影響手動操作）
     */
    private void updateAutoPressureControl() {
        switch (autoState) {
            case EXHAUSTING:
                doubleSolenoid.set(EXHAUST_VALUE);
                if (stateTimer.hasElapsed(FULL_EXHAUST_TIME_SEC)) {
                    if (targetFillTime > 0.0) {
                        autoState = AutoState.INFLATING;
                        stateTimer.restart();
                    } else {
                        doubleSolenoid.set(HOLD_VALUE);
                        autoState = AutoState.IDLE;
                    }
                }
                break;

            case INFLATING:
                doubleSolenoid.set(INFLATE_VALUE);
                if (stateTimer.hasElapsed(targetFillTime)) {
                    doubleSolenoid.set(HOLD_VALUE);
                    autoState = AutoState.IDLE;
                }
                break;
        }
    }

    @Override
    public void teleopPeriodic() {
        if (controller.getAButtonPressed()) {
            autoState = AutoState.IDLE;
            doubleSolenoid.set(DoubleSolenoid.Value.kForward);
        } else if (controller.getBButtonPressed()) {
            autoState = AutoState.IDLE;
            doubleSolenoid.set(DoubleSolenoid.Value.kReverse);
        } else if (controller.getXButtonPressed()) {
            autoState = AutoState.IDLE;
            doubleSolenoid.set(DoubleSolenoid.Value.kOff);
        }

        if (controller.getYButtonPressed()) {
            if (compressor.isEnabled()) {
                compressor.disable();       // 如果已經開了，就強制關閉
            } else {
                compressor.enableDigital(); // 如果本來是關的，就重新開啟自動打氣
            }
        }
        // 按下右肩鍵 (RB)：依 SmartDashboard 輸入的任意 mm 數值執行自動充氣
        if (controller.getRightBumperPressed()) {
        double customLength = SmartDashboard.getNumber(CUSTOM_LENGTH_KEY, 15.0);
        startAutoPressureControl(customLength);
    }

    updateAutoPressureControl();
        // 新增的氣壓控制狀態監控
        SmartDashboard.putString("Auto State", autoState.name());
        SmartDashboard.putNumber("Target Fill Time (s)", targetFillTime);
    }

    @Override
    public void disabledInit() {
        // 當機器人處於 Disabled 狀態時，WPILib 與 PCM 會基於安全機制自動停止空壓機打氣
        // 同時重置自動狀態並關閉閥門，避免重新 Enable 時殘留舊計時
        autoState = AutoState.IDLE;
        doubleSolenoid.set(HOLD_VALUE);
    }
}