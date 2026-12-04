
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

// 1. PINES DE HARDWARE

const int PWMA = 25;
const int AIN1 = 26;
const int AIN2 = 27;

const int encA = 18;
const int encB = 19;

const bool INVERTIR_MOTOR = true;


// 2. CALIBRACION MECANICA

// Encoder X4:
// 11 PPR x 45:1 x 4 = 1980 cuentas.

constexpr float CUENTAS_POR_VUELTA = 1980.0f;


// 3. PARAMETROS DEL CONTROL DIGITAL

const float Ts = 0.01f;   // 10 ms - 100 Hz

float Kp = 6.5f;
float Ki = 6.5f;
float Kd = 0.28f;

constexpr int PWM_MINIMO_CORRECCION = 25;

// 4. CONFIGURACION DE COMUNICACION

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;

constexpr size_t RX_BUFFER_SIZE = 128;

constexpr float TOLERANCIA_POSICION = 1.0f;
constexpr uint32_t TIEMPO_ESTABILIDAD_MS = 250;


// 5. VARIABLES DEL CONTROLADOR

enum class MetodoReferencia : uint8_t {
    STEP,
    LINE,
    CUBIC
};

MetodoReferencia metodoSeleccionado =
    MetodoReferencia::STEP;

float q_ref = 0.0f;
float q_actual = 0.0f;
float q_objetivoFinal = 0.0f;

float qi = 0.0f;
float qpi = 0.0f;
float qpf = 0.0f;

float ti = 0.0f;
float tf = 0.0f;

uint32_t kMuestra = 0;

float e_k = 0.0f;
float e_k1 = 0.0f;
float e_k2 = 0.0f;

float u_k = 0.0f;
float u_k1 = 0.0f;


// 6. VARIABLES DEL ENCODER X4

volatile int32_t contadorPulsos = 0;

volatile uint8_t estadoAnteriorEncoder = 0;

volatile uint32_t transicionesInvalidas = 0;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// 7. VARIABLES DEL TEMPORIZADOR

volatile bool banderaMuestreo = false;

hw_timer_t *timer = NULL;


// 8. ESTADOS DEL DISPOSITIVO

enum class EstadoDispositivo : uint8_t {
    IDLE,
    EXECUTING,
    COMPLETED,
    STOPPED,
    FAULT
};

EstadoDispositivo estadoDispositivo = EstadoDispositivo::IDLE;

bool movimientoActivo = false;

bool trayectoriaEnCurso = false;

bool dentroTolerancia = false;

uint32_t inicioToleranciaMs = 0;


// 9. VARIABLES DE COMUNICACION

char rxBuffer[RX_BUFFER_SIZE];

size_t rxIndex = 0;

bool rxOverflow = false;

bool sesionActiva = false;

uint32_t tiempoInicioMs = 0;

uint32_t ultimoEnvioTelemetria = 0;


// 10. INTERRUPCION DEL ENCODER X4

void IRAM_ATTR leerEncoder() {

    // Leer canales A y B.
    uint8_t A = gpio_get_level((gpio_num_t)encA);

    uint8_t B = gpio_get_level((gpio_num_t)encB);

    // Construir estado actual AB.
    uint8_t estadoActual = (A << 1) | B;

    portENTER_CRITICAL_ISR(&encoderMux);

    uint8_t anterior = estadoAnteriorEncoder;

    uint8_t transicion =
        (anterior << 2) | estadoActual;

    switch (transicion) {

        // SENTIDO POSITIVO

        case 0b0001:
        case 0b0111:
        case 0b1110:
        case 0b1000:

            contadorPulsos++;
            break;


        // SENTIDO NEGATIVO

        case 0b0010:
        case 0b0100:
        case 0b1011:
        case 0b1101:

            contadorPulsos--;
            break;


        // SIN CAMBIO O TRANSICION INVALIDA

        default:

            if (estadoActual != anterior && ((estadoActual ^ anterior) == 0b11)) {
                transicionesInvalidas++;
            }

            break;
    }

    estadoAnteriorEncoder = estadoActual;

    portEXIT_CRITICAL_ISR(&encoderMux);
}


// 11. LECTURA SEGURA DEL ENCODER

int32_t obtenerPulsosActuales() {

    int32_t pulsos;

    portENTER_CRITICAL(&encoderMux);

    pulsos = contadorPulsos;

    portEXIT_CRITICAL(&encoderMux);

    return pulsos;
}


float LeerPosicion() {

    int32_t pulsos = obtenerPulsosActuales();

    return (-pulsos * 360.0f) / CUENTAS_POR_VUELTA;
}


// 12. INTERRUPCION DEL TEMPORIZADOR

void IRAM_ATTR onTimer() {

    banderaMuestreo = true;
}


// 13. COMUNICACION SERIAL

const char* obtenerTextoEstado() {

    switch (estadoDispositivo) {

        case EstadoDispositivo::IDLE:
            return "IDLE";

        case EstadoDispositivo::EXECUTING:
            return "EXECUTING";

        case EstadoDispositivo::COMPLETED:
            return "COMPLETED";

        case EstadoDispositivo::STOPPED:
            return "STOPPED";

        case EstadoDispositivo::FAULT:
            return "FAULT";

        default:
            return "FAULT";
    }
}


void enviarEstado() {

    Serial.print("STATE,");
    Serial.println(obtenerTextoEstado());
}


void enviarACK(const char* operacion) {

    Serial.print("ACK,");
    Serial.println(operacion);
}


void enviarError(
    const char* operacion,
    const char* motivo
) {

    Serial.print("ERROR,");
    Serial.print(operacion);
    Serial.print(",");
    Serial.println(motivo);
}


// DATA,t,q_ref,q_actual,u_k,e_k

void enviarTelemetria() {

    float tiempo =
        (millis() - tiempoInicioMs) / 1000.0f;

    Serial.print("DATA,");
    Serial.print(tiempo, 3);

    Serial.print(",");
    Serial.print(q_ref, 3);

    Serial.print(",");
    Serial.print(q_actual, 3);

    Serial.print(",");
    Serial.print(u_k, 3);

    Serial.print(",");
    Serial.println(e_k, 3);
}


// 14. VALIDACION DE DATOS

bool convertirFloat(const char* texto, float& resultado) {

    if (texto == nullptr || *texto == '\0') {
        return false;
    }

    char* fin = nullptr;

    resultado = strtof(texto, &fin);

    if (fin == texto || *fin != '\0') {
        return false;
    }

    return isfinite(resultado);
}


char* recortarEspacios(char* texto) {

    while (*texto == ' ' || *texto == '\t') {
        texto++;
    }

    size_t longitud = strlen(texto);

    while (longitud > 0 &&(texto[longitud - 1] == ' ' || texto[longitud - 1] == '\t' || texto[longitud - 1] == '\r')) {
        texto[--longitud] = '\0';
    }

    return texto;
}


void convertirMayusculas(char* texto) {

    while (*texto) {

        if (*texto >= 'a' && *texto <= 'z') {
            *texto -= ('a' - 'A');
        }

        texto++;
    }
}


// 15. INTERPOLACION CUBICA

double interpolacion_cubica(
    double qi,
    double qf,
    double qpi,
    double qpf,
    double ti,
    double tf,
    double t
) {

    double T = tf - ti;

    if (T <= 0.0) {
        return NAN;
    }

    double a = qi;

    double b = qpi;

    double c = (3.0 / (T * T)) * (qf - qi) - (2.0 * qpi + qpf) / T;

    double d =(-2.0 / (T * T * T)) * (qf - qi) + (qpi + qpf) / (T * T);

    double tau = t - ti;

    double Q = a + b * tau + c * (tau * tau) + d * (tau * tau * tau);

    return Q;
}


// 16. INTERPOLACION LINEAL

double interpolacion_lineal(
    double qi,
    double qf,
    double ti,
    double tf,
    double t
) {

    double T = tf - ti;

    if (T <= 0.0) {
        return NAN;
    }

    double Q = (qf - qi) * (t - ti) / T + qi;

    return Q;
}


// 17. GENERADOR DE REFERENCIA

float GenerarReferencia() {

    switch (metodoSeleccionado) {

        case MetodoReferencia::STEP:

            trayectoriaEnCurso = false;

            return q_objetivoFinal;


        case MetodoReferencia::LINE: {

            double tiempoActual =
                ti + ((double)kMuestra * Ts);

            if (tiempoActual >= tf) {

                trayectoriaEnCurso = false;

                return q_objetivoFinal;
            }

            double referencia =
                interpolacion_lineal(
                    qi,
                    q_objetivoFinal,
                    ti,
                    tf,
                    tiempoActual
                );

            kMuestra++;

            return (float)referencia;
        }


        case MetodoReferencia::CUBIC: {

            double tiempoActual = ti + ((double)kMuestra * Ts);

            if (tiempoActual >= tf) {

                trayectoriaEnCurso = false;

                return q_objetivoFinal;
            }

            double referencia =
                interpolacion_cubica(
                    qi,
                    q_objetivoFinal,
                    qpi,
                    qpf,
                    ti,
                    tf,
                    tiempoActual
                );

            kMuestra++;

            return (float)referencia;
        }


        default:

            trayectoriaEnCurso = false;

            return q_actual;
    }
}


// 18. CONTROL DEL MOTOR


void MoveMotor(float nuevaReferencia) {

    // 1. Actualizar referencia.
    q_ref = nuevaReferencia;

    // 2. Leer posicion real.
    q_actual = LeerPosicion();

    // 3. Calcular error.
    e_k = q_ref - q_actual;


    // 4. Calcular PID incremental.
    float delta_u = Kp * (e_k - e_k1) + Ki * Ts * e_k + (Kd / Ts) * (e_k - 2.0f * e_k1 + e_k2);

    u_k = u_k1 + delta_u;


    // 5. Saturacion de salida.
    u_k = constrain(u_k, -255.0f, 255.0f);


    // 6. Actualizar estados discretos.
    e_k2 = e_k1;
    e_k1 = e_k;

    u_k1 = u_k;


    // 7. Determinar sentido de giro.
    bool giroPositivo = (u_k >= 0.0f);

    if (INVERTIR_MOTOR) {
        giroPositivo = !giroPositivo;
    }


    // 8. Calcular magnitud del PWM.
    float magnitudPWM = fabsf(u_k);

    int pwm = 0;

    // 9. Aplicar compensacion de zona muerta.
    if (magnitudPWM > 0.01f) {

        pwm = static_cast<int>(roundf(magnitudPWM));

        if (pwm < PWM_MINIMO_CORRECCION) {
            pwm = PWM_MINIMO_CORRECCION;
        }
    }


    // 10. Limitar salida.
    pwm = constrain(pwm, 0, 255);


    // 11. Accionar puente H.
    if (giroPositivo) {

        digitalWrite(AIN1, HIGH);
        digitalWrite(AIN2, LOW);
    }

    else {

        digitalWrite(AIN1, LOW);
        digitalWrite(AIN2, HIGH);
    }


    // 12. Aplicar PWM.
    analogWrite(PWMA, pwm);
}



// 19. SUPERVISION DEL MOVIMIENTO

void ActualizarEstadoMovimiento() {

    if (!movimientoActivo) {
        return;
    }

    // No declarar COMPLETED mientras
    // la trayectoria siga generando referencias.

    if (trayectoriaEnCurso) {

        dentroTolerancia = false;

        return;
    }


    // Comprobar error respecto al objetivo final.

    float errorFinal =
        q_objetivoFinal - q_actual;


    if (
        fabsf(errorFinal) <= TOLERANCIA_POSICION
    ) {

        if (!dentroTolerancia) {

            dentroTolerancia = true;

            inicioToleranciaMs = millis();
        }

        else if (
            millis() - inicioToleranciaMs
            >= TIEMPO_ESTABILIDAD_MS
        ) {

            movimientoActivo = false;

            estadoDispositivo =
                EstadoDispositivo::COMPLETED;

            enviarEstado();
        }
    }

    else {

        dentroTolerancia = false;
    }
}


// 20. INICIAR MOVIMIENTO

void iniciarMovimiento(
    float destino,
    MetodoReferencia metodo,
    float duracion,
    const char* operacion
) {

    if (
        estadoDispositivo ==
        EstadoDispositivo::FAULT
    ) {

        enviarError(operacion, "FAULT_ACTIVE");

        return;
    }

    if (movimientoActivo) {

        enviarError(operacion, "BUSY");

        return;
    }


    // Leer posicion actual.
    q_actual = LeerPosicion();

    qi = q_actual;

    q_objetivoFinal = destino;

    metodoSeleccionado = metodo;


    // Inicializar trayectoria.
    ti = 0.0f;
    tf = duracion;

    kMuestra = 0;

    qpi = 0.0f;
    qpf = 0.0f;


    // Reiniciar estados del PID.
    q_ref = q_actual;

    e_k = 0.0f;
    e_k1 = 0.0f;
    e_k2 = 0.0f;

    u_k = 0.0f;
    u_k1 = 0.0f;


    // Determinar si existe trayectoria.
    trayectoriaEnCurso = (metodo != MetodoReferencia::STEP);

    // Reiniciar supervision.
    tiempoInicioMs = millis();

    ultimoEnvioTelemetria = tiempoInicioMs;

    movimientoActivo = true;

    dentroTolerancia = false;

    estadoDispositivo = EstadoDispositivo::EXECUTING;

    enviarACK(operacion);

    enviarEstado();
}


// 21. PROCESAR MOVE

void procesarMove(char* campos[], size_t cantidad) {

    // Formato:
    // MOVE,METHOD,TARGET,DURATION

    if (cantidad != 4) {

        enviarError("MOVE", "BAD_FORMAT");

        return;
    }

    convertirMayusculas(campos[1]);

    const char* metodo = campos[1];

    MetodoReferencia metodoSolicitado;


    if (strcmp(metodo, "STEP") == 0) {
        metodoSolicitado = MetodoReferencia::STEP;
    }

    else if (strcmp(metodo, "LINE") == 0) {
        metodoSolicitado = MetodoReferencia::LINE;
    }

    else if (strcmp(metodo, "CUBIC") == 0) {

        metodoSolicitado = MetodoReferencia::CUBIC;
    }

    else {

        enviarError("MOVE", "INVALID_METHOD");

        return;
    }


    float destino = 0.0f;
    float duracion = 0.0f;


    if (!convertirFloat(campos[2], destino) || !convertirFloat(campos[3], duracion)) {

        enviarError("MOVE", "INVALID_NUMBER");

        return;
    }


    // Validar duracion.

    if (duracion < 0.0f ||(metodoSolicitado != MetodoReferencia::STEP && duracion <= 0.0f)) {

        enviarError("MOVE", "INVALID_DURATION");

        return;
    }


    iniciarMovimiento(
        destino,
        metodoSolicitado,
        duracion,
        "MOVE"
    );
}


// 22. HOME

void procesarHome() {

    iniciarMovimiento(
        0.0f,
        MetodoReferencia::STEP,
        0.0f,
        "HOME"
    );
}


// 23. STOP

void procesarStop() {

    // Obtener posicion actual.
    q_actual = LeerPosicion();


    // Mantener posicion alcanzada.
    q_objetivoFinal = q_actual;

    q_ref = q_actual;


    // Cancelar trayectoria.
    movimientoActivo = false;

    trayectoriaEnCurso = false;

    dentroTolerancia = false;


    // Reiniciar estados internos del PID.
    e_k = 0.0f;
    e_k1 = 0.0f;
    e_k2 = 0.0f;

    u_k = 0.0f;
    u_k1 = 0.0f;


    if (estadoDispositivo != EstadoDispositivo::FAULT) {
    
        estadoDispositivo = EstadoDispositivo::STOPPED;
    }


    // Aplicar freno.
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);

    analogWrite(PWMA, 0);


    enviarACK("STOP");

    enviarEstado();
}


// 24. PROCESAMIENTO DE COMANDOS

void procesarComando(char* linea) {

    linea = recortarEspacios(linea);

    if (*linea == '\0') {
        return;
    }


    char* campos[5] = {
        nullptr,
        nullptr,
        nullptr,
        nullptr,
        nullptr
    };

    size_t cantidad = 0;

    char* contexto = nullptr;

    char* token = strtok_r(linea, ",", &contexto);

    while (token != nullptr) {

        if (cantidad >= 5) {

            enviarError("PROTOCOL", "TOO_MANY_FIELDS");

            return;
        }

        campos[cantidad++] = recortarEspacios(token);

        token = strtok_r(nullptr, ",", &contexto);
    }


    if (cantidad == 0) {
        return;
    }

    convertirMayusculas(campos[0]);

    const char* comando = campos[0];


    // HELLO

    if (strcmp(comando, "HELLO") == 0) {

        if (cantidad != 1) {

            enviarError("HELLO", "BAD_FORMAT");

            return;
        }

        sesionActiva = true;

        Serial.println("READY,ESP32,1.0");

        return;
    }


    // Requerir handshake.

    if (!sesionActiva) {

        enviarError(
            "PROTOCOL",
            "SESSION_NOT_ESTABLISHED"
        );

        return;
    }


    // STATUS

    if (strcmp(comando, "STATUS") == 0) {

        if (cantidad != 1) {

            enviarError("STATUS", "BAD_FORMAT");

            return;
        }

        enviarEstado();

        return;
    }


    // MOVE

    if (strcmp(comando, "MOVE") == 0) {

        procesarMove(campos, cantidad);

        return;
    }


    // HOME

    if (strcmp(comando, "HOME") == 0) {

        if (cantidad != 1) {

            enviarError("HOME", "BAD_FORMAT");

            return;
        }

        procesarHome();

        return;
    }


    // STOP

    if (strcmp(comando, "STOP") == 0) {

        if (cantidad != 1) {

            enviarError("STOP", "BAD_FORMAT");

            return;
        }

        procesarStop();

        return;
    }


    // Comando desconocido.

    enviarError(comando, "UNKNOWN_COMMAND");
}


// 25. RECEPCION SERIAL NO BLOQUEANTE

void leerSerial() {

    while (Serial.available() > 0) {

        const char caracter =
            static_cast<char>(Serial.read());

        if (caracter == '\n') {

            if (rxOverflow) {

                enviarError(
                    "PROTOCOL",
                    "LINE_TOO_LONG"
                );
            }

            else {

                rxBuffer[rxIndex] = '\0';

                procesarComando(rxBuffer);
            }

            rxIndex = 0;

            rxOverflow = false;

            continue;
        }


        if (rxOverflow) {
            continue;
        }


        if (rxIndex < RX_BUFFER_SIZE - 1) {

            rxBuffer[rxIndex++] = caracter;
        }

        else {

            rxOverflow = true;
        }
    }
}


// 26. TELEMETRIA

void actualizarTelemetria() {

    if (!sesionActiva) {
        return;
    }

    uint32_t ahora = millis();

    if (
        ahora - ultimoEnvioTelemetria >= TELEMETRY_PERIOD_MS
    ) {

        ultimoEnvioTelemetria = ahora;

        enviarTelemetria();
    }
}


// 27. SETUP

void setup() {

    Serial.begin(SERIAL_BAUD);


    // CONFIGURACION DEL ENCODER

    pinMode(encA, INPUT_PULLUP);
    pinMode(encB, INPUT_PULLUP);


    // Registrar estado inicial AB.

    estadoAnteriorEncoder = (digitalRead(encA) << 1) | digitalRead(encB);


    // Interrupciones X4.

    attachInterrupt( digitalPinToInterrupt(encA), leerEncoder, CHANGE);

    attachInterrupt(digitalPinToInterrupt(encB),leerEncoder, CHANGE);


    // CONFIGURACION DEL PUENTE H

    pinMode(PWMA, OUTPUT);

    pinMode(AIN1, OUTPUT);

    pinMode(AIN2, OUTPUT);


    // Estado inicial seguro.

    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);

    analogWrite(PWMA, 0);


    // CONFIGURACION DEL TEMPORIZADOR

    #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)

        timer = timerBegin(1000000);

        timerAttachInterrupt(timer, &onTimer);

        timerAlarm(timer, 10000, true, 0);

    #else

        timer = timerBegin(0, 80, true);

        timerAttachInterrupt(timer, &onTimer, true);

        timerAlarmWrite(timer, 10000, true);

        timerAlarmEnable(timer);

    #endif


    // INICIALIZACION DE TIEMPOS

    tiempoInicioMs = millis();

    ultimoEnvioTelemetria = tiempoInicioMs;
}


// 28. LOOP PRINCIPAL

void loop() {

    // 1. Procesar comunicacion serial.

    leerSerial();


    // 2. Comprobar muestreo.

    bool ejecutarMuestreo = false;

    noInterrupts();

    if (banderaMuestreo) {

        banderaMuestreo = false;

        ejecutarMuestreo = true;
    }

    interrupts();


    // 3. Generar referencia y ejecutar PID.

    if (ejecutarMuestreo) {

        float referencia = GenerarReferencia();

        MoveMotor(referencia);

        ActualizarEstadoMovimiento();
    }


    // 4. Transmitir telemetria.

    actualizarTelemetria();
}
