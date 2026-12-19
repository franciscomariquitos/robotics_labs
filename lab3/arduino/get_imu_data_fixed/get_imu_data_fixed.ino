/*
 * LAB 3 — Trajectory Estimation Using IMU
 *
 * AQUISIÇÃO DE DADOS COM O ARDUINO UNO
 *
 * Sensor: Grove ICM20600
 *
 * O sensor fornece:
 *   - Aceleração nos 3 eixos: ax, ay, az
 *   - Velocidade angular nos 3 eixos: gx, gy, gz
 *
 * Formato transmitido:
 * t_us,ax_mg,ay_mg,az_mg,gx_dps,gy_dps,gz_dps
 *
 * Unidades:
 *   t_us    -> microssegundos [us]
 *   a       -> milig [mg]
 *   omega   -> graus por segundo [deg/s]
 *
 * Frequência de amostragem nominal: 100 Hz
 */

// Biblioteca de comunicação I2C.
// Permite comunicar com o sensor através dos sinais SDA e SCL.
#include <Wire.h>

// Biblioteca auxiliar para acesso aos registos I2C.
#include <I2Cdev.h>

// Biblioteca específica do sensor ICM20600.
#include <ICM20600.h>

// Cria o objeto IMU. 'true' seleciona o endereço I2C 0x69,
// tal como no sketch fornecido pelo professor.
ICM20600 imu(true);

// Período de amostragem: T_s = 10000 us => f_s = 100 Hz.
const uint32_t SAMPLE_PERIOD_US = 10000UL;
uint32_t lastSampleUS = 0;

// Sensibilidades NOMINAIS do datasheet para as escalas escolhidas.
// Não substituem a calibração experimental das Tasks 1 e 2.
const float ACC_LSB_PER_G = 16384.0f;   // Acelerómetro: +/-2 g
const float GYRO_LSB_PER_DPS = 131.0f; // Giroscópio: +/-250 deg/s

// =================================================
// SETUP — Executado uma única vez no arranque
// =================================================
void setup() {
  // Inicializa a comunicação I2C e a porta série USB.
  Wire.begin();
  Serial.begin(115200);

  // Inicializa o ICM20600.
  imu.initialize();

  // Verifica a identificação do sensor antes de iniciar a aquisição.
  // WHO_AM_I = 0x11 para o ICM20600.
  if (imu.getDeviceID() != 0x11) {
    Serial.println(F("# ERROR: ICM20600 nao detetado; verificar I2C e endereco"));
    while (true) {
      delay(1000);
    }
  }

  // Define explicitamente as escalas dos sensores.
  // +/-250 deg/s melhora a resolucao para movimentos lentos;
  // movimentos acima desta escala provocam saturacao.
  imu.setAccScaleRange(RANGE_2G);
  imu.setGyroScaleRange(RANGE_250_DPS);

  // Aguarda 500 ms para estabilização inicial (não é calibração).
  delay(500);

  // O prefixo '#' identifica uma linha de comentário para o Python.
  // F() guarda a string na memória do programa, poupando SRAM.
  Serial.println(F("# t_us,ax_mg,ay_mg,az_mg,gx_dps,gy_dps,gz_dps"));

  // Guarda o instante inicial para controlar a amostragem.
  lastSampleUS = micros();
}

// =================================================
// LOOP — Executado continuamente
// =================================================
void loop() {
  // Obtém o tempo desde o arranque, em microssegundos.
  const uint32_t now = micros();

  // Apenas lê quando decorreu o período de amostragem.
  // A subtração unsigned suporta o overflow de micros().
  if ((uint32_t)(now - lastSampleUS) < SAMPLE_PERIOD_US) {
    return;
  }
  lastSampleUS = now;

  // ---------------------------------------------
  // 1. Leitura do acelerómetro e do giroscópio
  // ---------------------------------------------
  // A biblioteca devolve inteiros em mg/deg/s nas funções
  // getAccelerationX() e getGyroscopeX(), perdendo resolução.
  // Por isso, lemos os registos digitais originais (int16_t).
  const int16_t raw_ax = imu.getRawAccelerationX();
  const int16_t raw_ay = imu.getRawAccelerationY();
  const int16_t raw_az = imu.getRawAccelerationZ();
  const int16_t raw_gx = imu.getRawGyroscopeX();
  const int16_t raw_gy = imu.getRawGyroscopeY();
  const int16_t raw_gz = imu.getRawGyroscopeZ();

  // ---------------------------------------------
  // 2. Timestamp da amostra
  // ---------------------------------------------
  // Marca aproximadamente o fim das seis leituras I2C.
  // Estas leituras não são rigorosamente simultâneas.
  const uint32_t sampleUS = micros();

  // ---------------------------------------------
  // 3. Conversão para unidades físicas nominais
  // ---------------------------------------------
  // a[mg] = raw / 16384 [g] * 1000 [mg/g]
  // omega[deg/s] = raw / 131 [LSB/(deg/s)]
  // Os biases, erros de escala e ruído serão tratados em Python.
  const float ax = 1000.0f * raw_ax / ACC_LSB_PER_G;
  const float ay = 1000.0f * raw_ay / ACC_LSB_PER_G;
  const float az = 1000.0f * raw_az / ACC_LSB_PER_G;
  const float gx = raw_gx / GYRO_LSB_PER_DPS;
  const float gy = raw_gy / GYRO_LSB_PER_DPS;
  const float gz = raw_gz / GYRO_LSB_PER_DPS;

  // ---------------------------------------------
  // 4. Transmissão dos dados pela porta série
  // ---------------------------------------------
  // Mesma sequência e unidades de acquire.py.
  // As vírgulas separam os sete campos de cada registo.
  Serial.print(sampleUS);
  Serial.print(','); Serial.print(ax, 2);
  Serial.print(','); Serial.print(ay, 2);
  Serial.print(','); Serial.print(az, 2);
  Serial.print(','); Serial.print(gx, 3);
  Serial.print(','); Serial.print(gy, 3);
  Serial.print(','); Serial.print(gz, 3);
  Serial.println();
}
