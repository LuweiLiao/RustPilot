// RustPilot STM32H743 Virtual Hardware-in-the-Loop Bridge for Renode (v0.9.0)
//
// Implements virtual CUAV X7+ SPI4 sensor hub + TIM5 PWM capture + USART1 UBX GPS injection:
//   - Virtual TDK ICM-42688-P (PA15 CS, WHO_AM_I=0x47, 14-byte big-endian TEMP+ACCEL+GYRO)
//   - Virtual TE MS5611-01BA03 (PG10 CS, CRC4-valid PROM + live ISA 24-bit D1/D2)
//   - Real TIM5 ARR/CCR1..4 hardware PWM readback -> ArduPilot SIM_JSON UDP 9002 (magic=18458)
//   - Live 10 Hz binary u-blox UBX-NAV-PVT (92B payload + Fletcher-8) injected into USART1

using System;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.UART;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class RustPilotSilBridge : ISPIPeripheral, IGPIOReceiver
    {
        private const ulong TIM5_ARR_ADDR  = 0x40000C2C;
        private const ulong TIM5_CCR1_ADDR = 0x40000C34;
        private const ulong TIM5_CCR2_ADDR = 0x40000C38;
        private const ulong TIM5_CCR3_ADDR = 0x40000C3C;
        private const ulong TIM5_CCR4_ADDR = 0x40000C40;

        private const ulong GPIOA_ODR_ADDR = 0x58020014;
        private const ulong GPIOG_ODR_ADDR = 0x58021814;

        private const ushort ARDUPILOT_JSON_MAGIC_16 = 18458;
        private const double GRAVITY_MSS = 9.80665;
        private const double EARTH_RADIUS_M = 6378137.0;

        // Official TE Connectivity MS5611-01BA03 calibration coefficients with valid CRC4
        private readonly ushort[] ms5611Prom = new ushort[8];

        private readonly IMachine machine;
        private readonly IBusController sysbus;
        private readonly string physicsHost;
        private readonly int physicsPort;
        private readonly ushort simRateHz;
        private readonly double homeLatDeg;
        private readonly double homeLonDeg;
        private readonly double homeAltM;

        private UdpClient udp;
        private IPEndPoint remoteEp;
        private uint frameCount;

        // Chip-select state (active-low; GPIO0 = PA15 ICM42688, GPIO1 = PG10 MS5611)
        private bool icmCsLow;
        private bool baroCsLow;

        // Active SPI transaction state
        private int txIndex;
        private byte activeCmd;
        private readonly byte[] icmBurst = new byte[14];
        private uint ms5611LatchedAdc;

        // Latest 6-DOF physics state (NED world + FRD body)
        private double simTimeS;
        private readonly double[] gyroFrd = new double[3];
        private readonly double[] accelFrd = new double[3] { 0.0, 0.0, -GRAVITY_MSS };
        private readonly double[] posNed = new double[3];
        private readonly double[] velNed = new double[3];
        private readonly double[] attRpy = new double[3];
        private readonly ushort[] lastPwm = new ushort[16];
        private bool physicsConnected;
        private IUART cachedUsart1;

        public RustPilotSilBridge(
            IMachine machine,
            string physicsHost = "127.0.0.1",
            int physicsPort = 9002,
            int simRateHz = 200,
            double homeLatDeg = 31.2304,
            double homeLonDeg = 121.4737,
            double homeAltM = 10.0)
        {
            this.machine = machine;
            this.sysbus = machine.SystemBus;
            this.physicsHost = physicsHost;
            this.physicsPort = physicsPort;
            this.simRateHz = (ushort)Math.Max(25, Math.Min(2000, simRateHz));
            this.homeLatDeg = homeLatDeg;
            this.homeLonDeg = homeLonDeg;
            this.homeAltM = homeAltM;

            InitMs5611Prom();
            for (int i = 0; i < 16; i++)
            {
                lastPwm[i] = 1000;
            }
            InitUdp();
            PackIcmBurst();
            this.Log(LogLevel.Info, "RustPilotSilBridge ready -> ArduPilot JSON UDP {0}:{1} @ {2} Hz",
                this.physicsHost, this.physicsPort, this.simRateHz);
        }

        private void InitUdp()
        {
            try
            {
                udp = new UdpClient(0);
                udp.Client.ReceiveTimeout = 20;
                remoteEp = new IPEndPoint(IPAddress.Parse(physicsHost), physicsPort);
            }
            catch (Exception ex)
            {
                this.Log(LogLevel.Warning, "UDP init failed: {0}", ex.Message);
            }
        }

        private void InitMs5611Prom()
        {
            ms5611Prom[0] = 0x0001;
            ms5611Prom[1] = 40127; // C1
            ms5611Prom[2] = 36924; // C2
            ms5611Prom[3] = 23317; // C3
            ms5611Prom[4] = 23282; // C4
            ms5611Prom[5] = 33464; // C5
            ms5611Prom[6] = 28312; // C6
            ms5611Prom[7] = 0x0000;
            ms5611Prom[7] = ComputeMs5611Crc4(ms5611Prom);
            ms5611LatchedAdc = ComputeMs5611D1(IsaPressurePa(homeAltM));
        }

        private static ushort ComputeMs5611Crc4(ushort[] promSrc)
        {
            var prom = new ushort[8];
            Array.Copy(promSrc, prom, 8);
            prom[7] &= 0xFF00;
            ushort nRem = 0;
            for (int cnt = 0; cnt < 16; cnt++)
            {
                if ((cnt & 1) == 1)
                    nRem ^= (ushort)(prom[cnt >> 1] & 0x00FF);
                else
                    nRem ^= (ushort)(prom[cnt >> 1] >> 8);
                for (int b = 0; b < 8; b++)
                {
                    if ((nRem & 0x8000) != 0)
                        nRem = (ushort)((nRem << 1) ^ 0x3000);
                    else
                        nRem <<= 1;
                }
            }
            return (ushort)((nRem >> 12) & 0x000F);
        }

        private static double IsaPressurePa(double altM)
        {
            double h = Math.Max(-500.0, Math.Min(11000.0, altM));
            return 101325.0 * Math.Pow(1.0 - 2.25577e-5 * h, 5.25588);
        }

        private uint ComputeMs5611D1(double pressurePa)
        {
            // At T = 20.00 C (dT = 0, D2 = C5 * 256):
            // P = ((D1 * C1 * 2^15) / 2^21 - C2 * 2^16) / 2^15
            double off = (double)ms5611Prom[2] * 65536.0;
            double sens = (double)ms5611Prom[1] * 32768.0;
            double d1 = ((pressurePa * 32768.0 + off) * 2097152.0) / sens;
            long clamped = Math.Max(0L, Math.Min(0xFFFFFFL, (long)Math.Round(d1)));
            return (uint)clamped;
        }

        private uint ComputeMs5611D2()
        {
            return (uint)ms5611Prom[5] * 256u;
        }

        public void Reset()
        {
            txIndex = 0;
            activeCmd = 0;
            frameCount = 0;
            simTimeS = 0.0;
            icmCsLow = false;
            baroCsLow = false;
            Array.Clear(gyroFrd, 0, 3);
            accelFrd[0] = 0.0;
            accelFrd[1] = 0.0;
            accelFrd[2] = -GRAVITY_MSS;
            Array.Clear(posNed, 0, 3);
            Array.Clear(velNed, 0, 3);
            Array.Clear(attRpy, 0, 3);
            PackIcmBurst();
        }

        public void OnGPIO(int number, bool value)
        {
            if (number == 0)
            {
                bool nowLow = !value;
                if (nowLow != icmCsLow)
                {
                    icmCsLow = nowLow;
                    txIndex = 0;
                }
            }
            else if (number == 1)
            {
                bool nowLow = !value;
                if (nowLow != baroCsLow)
                {
                    baroCsLow = nowLow;
                    txIndex = 0;
                }
            }
        }

        public void FinishTransmission()
        {
            txIndex = 0;
        }

        private void RefreshCsFromGpioIfNeeded()
        {
            // Fallback guard if GPIO edge notification hasn't fired yet
            uint odrA = sysbus.ReadDoubleWord(GPIOA_ODR_ADDR);
            uint odrG = sysbus.ReadDoubleWord(GPIOG_ODR_ADDR);
            icmCsLow = (odrA & (1u << 15)) == 0;
            baroCsLow = (odrG & (1u << 10)) == 0;
        }

        public byte Transmit(byte data)
        {
            RefreshCsFromGpioIfNeeded();
            byte resp = 0xFF;

            if (icmCsLow && !baroCsLow)
            {
                resp = HandleIcm42688Byte(data);
            }
            else if (baroCsLow && !icmCsLow)
            {
                resp = HandleMs5611Byte(data);
            }

            txIndex++;
            return resp;
        }

        private byte HandleIcm42688Byte(byte data)
        {
            if (txIndex == 0)
            {
                activeCmd = data;
                bool isRead = (activeCmd & 0x80) != 0;
                byte reg = (byte)(activeCmd & 0x7F);
                if (isRead && reg == 0x1D) // REG_TEMP_DATA1 14-byte IMU burst
                {
                    StepPhysicsLockstep();
                    PackIcmBurst();
                }
                return 0x00;
            }

            bool read = (activeCmd & 0x80) != 0;
            byte regAddr = (byte)(activeCmd & 0x7F);
            if (!read)
            {
                return 0x00;
            }

            if (regAddr == 0x75 && txIndex == 1) // REG_WHO_AM_I
            {
                return 0x47;
            }

            if (regAddr == 0x1D && txIndex >= 1 && txIndex <= 14)
            {
                return icmBurst[txIndex - 1];
            }

            return 0x00;
        }

        private byte HandleMs5611Byte(byte data)
        {
            if (txIndex == 0)
            {
                activeCmd = data;
                if (activeCmd >= 0x40 && activeCmd <= 0x48) // CMD_CONVERT_D1_*
                {
                    double altM = homeAltM - posNed[2];
                    ms5611LatchedAdc = ComputeMs5611D1(IsaPressurePa(altM));
                }
                else if (activeCmd >= 0x50 && activeCmd <= 0x58) // CMD_CONVERT_D2_*
                {
                    ms5611LatchedAdc = ComputeMs5611D2();
                }
                return 0x00;
            }

            if (activeCmd == 0x00) // CMD_ADC_READ (24-bit big-endian)
            {
                if (txIndex == 1) return (byte)((ms5611LatchedAdc >> 16) & 0xFF);
                if (txIndex == 2) return (byte)((ms5611LatchedAdc >> 8) & 0xFF);
                if (txIndex == 3) return (byte)(ms5611LatchedAdc & 0xFF);
                return 0x00;
            }

            if (activeCmd >= 0xA0 && activeCmd <= 0xAE && (activeCmd & 1) == 0)
            {
                int idx = (activeCmd - 0xA0) >> 1;
                ushort w = ms5611Prom[idx];
                if (txIndex == 1) return (byte)((w >> 8) & 0xFF);
                if (txIndex == 2) return (byte)(w & 0xFF);
            }

            return 0x00;
        }

        private void ReadTim5PwmUs()
        {
            uint arr = sysbus.ReadDoubleWord(TIM5_ARR_ADDR);
            if (arr == 0)
            {
                for (int i = 0; i < 4; i++) lastPwm[i] = 1000;
                return;
            }

            double periodCounts = (double)arr + 1.0;
            uint[] ccrs = new uint[4]
            {
                sysbus.ReadDoubleWord(TIM5_CCR1_ADDR),
                sysbus.ReadDoubleWord(TIM5_CCR2_ADDR),
                sysbus.ReadDoubleWord(TIM5_CCR3_ADDR),
                sysbus.ReadDoubleWord(TIM5_CCR4_ADDR),
            };

            // TIM5 runs at 400 Hz -> 2500 us full period
            for (int i = 0; i < 4; i++)
            {
                double us = ((double)ccrs[i] / periodCounts) * 2500.0;
                int clamped = (int)Math.Round(Math.Max(1000.0, Math.Min(2000.0, us)));
                lastPwm[i] = (ushort)clamped;
            }
        }

        private void StepPhysicsLockstep()
        {
            ReadTim5PwmUs();
            frameCount++;

            if (udp == null || remoteEp == null)
            {
                return;
            }

            // Pack standard 40-byte ArduPilot SIM_JSON servo_packet_16
            var pkt = new byte[40];
            pkt[0] = (byte)(ARDUPILOT_JSON_MAGIC_16 & 0xFF);
            pkt[1] = (byte)((ARDUPILOT_JSON_MAGIC_16 >> 8) & 0xFF);
            pkt[2] = (byte)(simRateHz & 0xFF);
            pkt[3] = (byte)((simRateHz >> 8) & 0xFF);
            pkt[4] = (byte)(frameCount & 0xFF);
            pkt[5] = (byte)((frameCount >> 8) & 0xFF);
            pkt[6] = (byte)((frameCount >> 16) & 0xFF);
            pkt[7] = (byte)((frameCount >> 24) & 0xFF);
            for (int i = 0; i < 16; i++)
            {
                int off = 8 + i * 2;
                pkt[off] = (byte)(lastPwm[i] & 0xFF);
                pkt[off + 1] = (byte)((lastPwm[i] >> 8) & 0xFF);
            }

            try
            {
                udp.Send(pkt, pkt.Length, remoteEp);
                IPEndPoint anyEp = new IPEndPoint(IPAddress.Any, 0);
                byte[] rx = udp.Receive(ref anyEp);
                string json = Encoding.ASCII.GetString(rx);
                if (ParseFdmJson(json))
                {
                    if (!physicsConnected)
                    {
                        physicsConnected = true;
                        this.Log(LogLevel.Info, "Co-sim lockstep locked with physics server {0}:{1}",
                            physicsHost, physicsPort);
                    }
                }
            }
            catch (SocketException)
            {
                // Non-fatal timeout if physics server starts slightly later
            }
            catch (Exception ex)
            {
                this.Log(LogLevel.Warning, "Physics bridge UDP error: {0}", ex.Message);
            }

            // Inject 10 Hz real binary UBX-NAV-PVT GPS frames into STM32H7 USART1
            int gpsDiv = Math.Max(1, simRateHz / 10);
            if ((frameCount % (uint)gpsDiv) == 0)
            {
                InjectUbxNavPvtToUsart1();
            }

            if ((frameCount % simRateHz) == 0)
            {
                this.Log(LogLevel.Info,
                    "[STM32H743 Co-Sim] t={0:F2}s frames={1} pwm=[{2},{3},{4},{5}] alt={6:F2}m rpy=({7:F1},{8:F1},{9:F1})deg",
                    simTimeS, frameCount, lastPwm[0], lastPwm[1], lastPwm[2], lastPwm[3],
                    -posNed[2],
                    attRpy[0] * 180.0 / Math.PI,
                    attRpy[1] * 180.0 / Math.PI,
                    attRpy[2] * 180.0 / Math.PI);
            }
        }

        private void PackIcmBurst()
        {
            // CUAV X7+ ICM-42688-P mounting is SensorRotation::Pitch180Yaw270:
            //   body_frd = (sensor_y, sensor_x, -sensor_z)
            // This rotation is an involution (its own inverse):
            //   sensor = (body_y, body_x, -body_z)
            double axS = accelFrd[1];
            double ayS = accelFrd[0];
            double azS = -accelFrd[2];

            double gxS = gyroFrd[1];
            double gyS = gyroFrd[0];
            double gzS = -gyroFrd[2];

            short tRaw = ClampI16(Math.Round((36.5 - 25.0) * 132.48));
            double accelScale = 2048.0 / GRAVITY_MSS;
            double gyroScale = (180.0 / Math.PI) * 16.4;

            short axRaw = ClampI16(Math.Round(axS * accelScale));
            short ayRaw = ClampI16(Math.Round(ayS * accelScale));
            short azRaw = ClampI16(Math.Round(azS * accelScale));
            short gxRaw = ClampI16(Math.Round(gxS * gyroScale));
            short gyRaw = ClampI16(Math.Round(gyS * gyroScale));
            short gzRaw = ClampI16(Math.Round(gzS * gyroScale));

            WriteBe16(icmBurst, 0, tRaw);
            WriteBe16(icmBurst, 2, axRaw);
            WriteBe16(icmBurst, 4, ayRaw);
            WriteBe16(icmBurst, 6, azRaw);
            WriteBe16(icmBurst, 8, gxRaw);
            WriteBe16(icmBurst, 10, gyRaw);
            WriteBe16(icmBurst, 12, gzRaw);
        }

        private static short ClampI16(double v)
        {
            if (v > 32600.0) return 32600;
            if (v < -32600.0) return -32600;
            return (short)v;
        }

        private static void WriteBe16(byte[] dst, int off, short v)
        {
            dst[off] = (byte)((v >> 8) & 0xFF);
            dst[off + 1] = (byte)(v & 0xFF);
        }

        private void InjectUbxNavPvtToUsart1()
        {
            if (cachedUsart1 == null)
            {
                if (machine.TryGetByName<IUART>("sysbus.usart1", out var u))
                {
                    cachedUsart1 = u;
                }
                else
                {
                    return;
                }
            }

            // Build standard 92-byte UBX-NAV-PVT (class=0x01, id=0x07) payload
            var payload = new byte[92];
            uint iTowMs = (uint)(simTimeS * 1000.0);
            WriteLe32(payload, 0, iTowMs);
            payload[20] = 3;    // fixType = 3D fix
            payload[21] = 0x01; // flags = gnssFixOK
            payload[23] = 14;   // numSV = 14 satellites

            double latRad = homeLatDeg * Math.PI / 180.0;
            double dLatDeg = (posNed[0] / EARTH_RADIUS_M) * (180.0 / Math.PI);
            double dLonDeg = (posNed[1] / (EARTH_RADIUS_M * Math.Max(1e-4, Math.Cos(latRad)))) * (180.0 / Math.PI);
            int latE7 = (int)Math.Round((homeLatDeg + dLatDeg) * 1e7);
            int lonE7 = (int)Math.Round((homeLonDeg + dLonDeg) * 1e7);
            int hMslMm = (int)Math.Round((homeAltM - posNed[2]) * 1000.0);

            WriteLe32(payload, 24, unchecked((uint)lonE7));
            WriteLe32(payload, 28, unchecked((uint)latE7));
            WriteLe32(payload, 32, unchecked((uint)hMslMm)); // height ellipsoid
            WriteLe32(payload, 36, unchecked((uint)hMslMm)); // hMSL
            WriteLe32(payload, 40, 600);  // hAcc = 0.6 m
            WriteLe32(payload, 44, 800);  // vAcc = 0.8 m

            int vnMm = (int)Math.Round(velNed[0] * 1000.0);
            int veMm = (int)Math.Round(velNed[1] * 1000.0);
            int vdMm = (int)Math.Round(velNed[2] * 1000.0);
            int gSpdMm = (int)Math.Round(Math.Sqrt(velNed[0] * velNed[0] + velNed[1] * velNed[1]) * 1000.0);
            double hdgDeg = attRpy[2] * 180.0 / Math.PI;
            if (hdgDeg < 0.0) hdgDeg += 360.0;
            int headMot1e5 = (int)Math.Round(hdgDeg * 1e5);

            WriteLe32(payload, 48, unchecked((uint)vnMm));
            WriteLe32(payload, 52, unchecked((uint)veMm));
            WriteLe32(payload, 56, unchecked((uint)vdMm));
            WriteLe32(payload, 60, unchecked((uint)gSpdMm));
            WriteLe32(payload, 64, unchecked((uint)headMot1e5));
            WriteLe32(payload, 68, 150);  // sAcc = 0.15 m/s
            WriteLe16(payload, 76, 85);   // pDOP = 0.85

            var frame = new byte[100];
            frame[0] = 0xB5;
            frame[1] = 0x62;
            frame[2] = 0x01; // NAV
            frame[3] = 0x07; // PVT
            frame[4] = 92;
            frame[5] = 0;
            Array.Copy(payload, 0, frame, 6, 92);

            byte ckA = 0, ckB = 0;
            for (int i = 2; i < 98; i++)
            {
                ckA = (byte)(ckA + frame[i]);
                ckB = (byte)(ckB + ckA);
            }
            frame[98] = ckA;
            frame[99] = ckB;

            for (int i = 0; i < frame.Length; i++)
            {
                cachedUsart1.WriteChar(frame[i]);
            }
        }

        private static void WriteLe16(byte[] dst, int off, ushort v)
        {
            dst[off] = (byte)(v & 0xFF);
            dst[off + 1] = (byte)((v >> 8) & 0xFF);
        }

        private static void WriteLe32(byte[] dst, int off, uint v)
        {
            dst[off] = (byte)(v & 0xFF);
            dst[off + 1] = (byte)((v >> 8) & 0xFF);
            dst[off + 2] = (byte)((v >> 16) & 0xFF);
            dst[off + 3] = (byte)((v >> 24) & 0xFF);
        }

        private bool ParseFdmJson(string json)
        {
            if (!TryExtractDouble(json, "\"timestamp\"", out double ts))
                return false;
            if (!TryExtractVec3(json, "\"gyro\"", gyroFrd))
                return false;
            if (!TryExtractVec3(json, "\"accel_body\"", accelFrd))
                return false;
            TryExtractVec3(json, "\"position\"", posNed);
            TryExtractVec3(json, "\"velocity\"", velNed);
            TryExtractVec3(json, "\"attitude\"", attRpy);
            simTimeS = ts;
            return true;
        }

        private static bool TryExtractDouble(string json, string key, out double val)
        {
            val = 0.0;
            int idx = json.IndexOf(key, StringComparison.Ordinal);
            if (idx < 0) return false;
            int colon = json.IndexOf(':', idx + key.Length);
            if (colon < 0) return false;
            int start = colon + 1;
            while (start < json.Length && char.IsWhiteSpace(json[start])) start++;
            int end = start;
            while (end < json.Length)
            {
                char c = json[end];
                if ((c >= '0' && c <= '9') || c == '+' || c == '-' || c == '.' || c == 'e' || c == 'E')
                    end++;
                else
                    break;
            }
            if (end <= start) return false;
            return double.TryParse(
                json.Substring(start, end - start),
                NumberStyles.Float,
                CultureInfo.InvariantCulture,
                out val);
        }

        private static bool TryExtractVec3(string json, string key, double[] dst)
        {
            int idx = json.IndexOf(key, StringComparison.Ordinal);
            if (idx < 0) return false;
            int open = json.IndexOf('[', idx + key.Length);
            if (open < 0) return false;
            int close = json.IndexOf(']', open + 1);
            if (close < 0) return false;
            string[] parts = json.Substring(open + 1, close - open - 1).Split(',');
            if (parts.Length < 3) return false;
            if (!double.TryParse(parts[0].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double a)) return false;
            if (!double.TryParse(parts[1].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double b)) return false;
            if (!double.TryParse(parts[2].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double c)) return false;
            dst[0] = a;
            dst[1] = b;
            dst[2] = c;
            return true;
        }
    }

    /// Minimal stateful STM32H743 PWR peripheral (0x58024800, 1 KiB) for embassy-stm32 RCC/PWR init.
    /// Stores written control bits (CR1.DBP, CR3, D3CR.VOS) and reflects ACTVOSRDY/VOSRDY/USB33RDY.
    public class RustPilotStm32H7Pwr : IDoubleWordPeripheral, IKnownSize
    {
        private readonly uint[] regs = new uint[256];

        public long Size => 0x400;

        public RustPilotStm32H7Pwr()
        {
            Reset();
        }

        public void Reset()
        {
            Array.Clear(regs, 0, regs.Length);
            regs[0x04 >> 2] = 0x0000_6000; // CSR1: ACTVOSRDY=1, ACTVOS=1 (Scale3)
            regs[0x0C >> 2] = 0x0000_0042; // CR3: LDOEN=1, SCUEN=1
            regs[0x18 >> 2] = 0x0000_6000; // D3CR: VOSRDY=1, VOS=1 (Scale3)
        }

        public uint ReadDoubleWord(long offset)
        {
            if (offset < 0 || offset >= Size) return 0;
            int idx = (int)(offset >> 2);
            uint v = regs[idx];
            if (offset == 0x04) // CSR1
            {
                uint vos = (regs[0x18 >> 2] >> 14) & 0x3u;
                v = (v & ~0xC000u) | (vos << 14) | (1u << 13); // ACTVOSRDY
            }
            else if (offset == 0x0C) // CR3
            {
                v |= (1u << 26); // USB33RDY
            }
            else if (offset == 0x18) // D3CR
            {
                v |= (1u << 13); // VOSRDY
            }
            return v;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if (offset < 0 || offset >= Size) return;
            regs[offset >> 2] = value;
        }
    }
}
