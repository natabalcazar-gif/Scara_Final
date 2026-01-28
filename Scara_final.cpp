#include <stdio.h>
#include "pico/stdlib.h"
//libreria que permite acceder a los pines de la placa
#include "hardware/gpio.h"
//liberia para el pwm
#include "hardware/pwm.h"
//libreria para calculos matematicos
#include <math.h>
#include "hardware/irq.h"
#include <map> //libereia para el mapeo--> Propio de C++
//Definimos los parametros del robot como macros
#define PI 3.141592653589793
#define DEG2RAD(deg) ((deg) * PI / 180.0) //Conversion a radianes

// Parámetros del robot
float r1 = 15.0;
float r2 = 15.0;
float z_min = -2.0, z_max = 0.0;  // Rango de la prismática

//PIN de habilitacion de Driver
#define Habi_PIN 20

//Finales de carrera ---> entradas como pulsadores
//Motor 1 
#define Fc1_PIN 2 //final de carrera derecho
#define Fc2_PIN 3 //final de carrera izquierdo
//Motor 2
#define Fc3_PIN 6 //final de carrera derecho
#define Fc4_PIN 7 //Final de carrera izquierdo

//Servo
#define SERVO_PIN 16

// Motor class with two encoder pins (A and B) for each motor
class Motor {
private:
    const uint ENA_PIN;  // PWM pin for speed control
    const uint IN1_PIN;  // Motor direction pin 1
    const uint IN2_PIN;  // Motor direction pin 2
    const uint ENCODER_A_PIN;  // Encoder A pin
    const uint ENCODER_B_PIN;  // Encoder B pin
    const int TICKS_PER_REV;  // Encoder resolution (ticks per revolution)
    const float GR;  // Gear ratio

    uint pwmSlice;  // PWM slice for motor control

    // PID controller variables (placeholders)
    float Kp, Ki, Kd;
    float previous_error = 0.0f;
    float integral = 0.0f;
    float dt = 0.1f;  // Time step for PID calculations

    // Encoder tracking variables
    volatile int32_t encoder_ticks = 0;
    int32_t last_ticks = 0;
    float filtered_rpm = 0.0f;
    static constexpr float alpha = 0.15f;  // Low-pass filter coefficient

    // Map to store motor instances by encoder pins--> saber a que instancia de motor pertenece 
    static std::map<uint, Motor*> motor_map;

    // Static interrupt handler (for both A and B pins)
    static void encoder_irq_handler(uint gpio, uint32_t events) {

        // Print to verify if the interrupt is actually triggered
        //printf("Interrupt handler called for GPIO pin: %d\n", gpio);

       if (motor_map.find(gpio) != motor_map.end()) {
            motor_map[gpio]->handle_encoder_interrupt(gpio, events);
        }

    }

    // Non-static method to process encoder interrupts
    void handle_encoder_interrupt(uint gpio, uint32_t events) {
        bool encoder_a = gpio_get(ENCODER_A_PIN);
        bool encoder_b = gpio_get(ENCODER_B_PIN);

        // Print to check when an interrupt happens and the state of the pins
        //printf("Interrupt on pin %d (A: %d, B: %d)\n", gpio, encoder_a, encoder_b);

        if (gpio == ENCODER_A_PIN) {
            // Process A pin interrupt
            if ((encoder_a && !encoder_b) || (!encoder_a && encoder_b)) {
                encoder_ticks++;  // Forward direction
            } else {
                encoder_ticks--;  // Reverse direction
            }
        } else if (gpio == ENCODER_B_PIN) {
            // Process B pin interrupt
            if ((encoder_a && !encoder_b) || (!encoder_a && encoder_b)) {
                encoder_ticks--;  // Reverse direction
            } else {
                encoder_ticks++;  // Forward direction
            }
        }

        // Print the updated tick count after processing the interrupt
        printf("Updated ticks: %d\n", encoder_ticks);
    }

public:
    // Constructor to initialize the motor with pins and settings
    Motor(uint ena_pin, uint in1_pin, uint in2_pin,
          uint enc_a_pin, uint enc_b_pin, int ticks_per_rev = 3200,
          float gear_ratio = 50.0f, float kp = 0.1158f, float ki = 0.4634f, float kd = 0.0f)
        : ENA_PIN(ena_pin), IN1_PIN(in1_pin), IN2_PIN(in2_pin),
          ENCODER_A_PIN(enc_a_pin), ENCODER_B_PIN(enc_b_pin),
          TICKS_PER_REV(ticks_per_rev), GR(gear_ratio), Kp(kp), Ki(ki), Kd(kd) {
        
        // Register this motor's encoder pins in the motor map
        motor_map[ENCODER_A_PIN] = this;
        motor_map[ENCODER_B_PIN] = this;

        // Initialize motor driver pins
        gpio_init(IN1_PIN);
        gpio_init(IN2_PIN);
        gpio_set_dir(IN1_PIN, GPIO_OUT);
        gpio_set_dir(IN2_PIN, GPIO_OUT);

        // Set up PWM for speed control
        gpio_set_function(ENA_PIN, GPIO_FUNC_PWM);
        pwmSlice = pwm_gpio_to_slice_num(ENA_PIN);
        pwm_set_wrap(pwmSlice, 12499);
        pwm_set_chan_level(pwmSlice, PWM_CHAN_A, 0);
        pwm_set_enabled(pwmSlice, true);

        // Initialize encoder pins
        gpio_init(ENCODER_A_PIN);
        gpio_init(ENCODER_B_PIN);
        gpio_set_dir(ENCODER_A_PIN, GPIO_IN);
        gpio_set_dir(ENCODER_B_PIN, GPIO_IN);
        //gpio_pull_up(ENCODER_A_PIN);
        //gpio_pull_up(ENCODER_B_PIN);
        
        // Print debug info for the encoder pin setup
        //printf("Encoder pins setup: A (pin %d) and B (pin %d)\n", ENCODER_A_PIN, ENCODER_B_PIN);

        // Register interrupts for encoder pins
        // Registrar el callback global una única vez ANTES de habilitar interrupciones

        gpio_set_irq_enabled_with_callback(ENCODER_A_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &encoder_irq_handler);
        gpio_set_irq_enabled_with_callback(ENCODER_B_PIN, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, &encoder_irq_handler);
        // Print debug info for the interrupt setup
        //printf("Interrupts enabled for A (pin %d) and B (pin %d)\n", ENCODER_A_PIN, ENCODER_B_PIN);
    }

    // Método para obtener el número de ticks del encoder
    int32_t get_ticks() {
        return encoder_ticks;
    }

    // Método para reiniciar los ticks del encoder
    void reset_encoder_ticks() {
        encoder_ticks = 0;
    }

    // Method to control motor speed and direction
    void set_motor(float speed) {
        uint16_t pwm_value = (uint16_t)fabs(speed);

        if (speed > 0) {
            gpio_put(IN1_PIN, 1);
            gpio_put(IN2_PIN, 0);
        } else if (speed < 0) {
            gpio_put(IN1_PIN, 0);
            gpio_put(IN2_PIN, 1);
        } else {
            gpio_put(IN1_PIN, 0);
            gpio_put(IN2_PIN, 0);
        }

        pwm_set_gpio_level(ENA_PIN, (uint16_t)(pwm_value * 12499 / 100));
    }

    // Method to calculate and return RPM
    void calculate_rpm(float* revs, float* rpm) {
        int32_t ticks_since_last = encoder_ticks - last_ticks;
        last_ticks = encoder_ticks;

        *revs = encoder_ticks / TICKS_PER_REV;

        float raw_rpm = ((float)ticks_since_last / TICKS_PER_REV) * (60.0f / dt) * (1.0f / GR);
        *rpm = apply_low_pass_filter(raw_rpm);
    }

    // Low-pass filter for RPM
    float apply_low_pass_filter(float raw_rpm) {
        filtered_rpm = alpha * raw_rpm + (1.0f - alpha) * filtered_rpm;
        return filtered_rpm;
    }

};

// Initialize the static motor map
std::map<uint, Motor*> Motor::motor_map;

// Create a motor object with specific motor and encoder pins, and PID parameters
// Motor(uint ena_pin = 11, uint in1_pin = 13, uint in2_pin = 12, uint enc_a_pin = 26, uint enc_b_pin = 27, int ticks_per_rev = 64, float gear_ratio = 50.0f, float kp = 0.1158f, float ki = 0.4634f, float kd = 0.0f)

Motor motor1(11, 13, 12, 27, 26, 3200, 50.0f, 1.9047f, 13.33f, 0.0f);     // (25, 11, 13, 12, 26, 27, 64, 50.0f, 0.1f, 0.1f, 0.01f);

Motor motor2(19, 18, 21, 14, 15, 3200, 50.0f, 2.8290f, 20.0f, 0.0f);  


//Conversion de grados a ticks para mover el Scara a la posicion deseada--> misma fn para los dos encoders porque son iguales
int32_t degrees_to_ticks_encoder(float degrees) {
    const int CPR= 64; // cuadratura del encoder
    const float Gear_Ratio= 50;
    float ticks_per_revolution = CPR * Gear_Ratio;
    return (int32_t)((degrees * ticks_per_revolution) / 360.0f);
}


// Verifica si el punto ingresado por consola está en el workspace
bool estaEnWorkspace(float x, float y, float z) {
    // Convertimos el rango de ángulos en radianes
    //muestreamos de -150 a 150 con un paso de 10 --> paso pequeño mas precision(+puntos) pero mas lento (si acaso lo cambiamos)
    for (float t1 = DEG2RAD(-150); t1 <= DEG2RAD(150); t1 += DEG2RAD(10)) {
        for (float t2 = DEG2RAD(-150); t2 <= DEG2RAD(150); t2 += DEG2RAD(10)) {
            for (float d = 0.0; d <= 2.0; d += 0.2) {  //Desplazamiento en Z (del prismatico)
                //CINEMATICA DIRECTA--> Puntos alcazanzables por el robot con las posibles combinaciones
                float x_calc = r1 * cos(t1) + r2 * cos(t1 + t2);
                float y_calc = r1 * sin(t1) + r2 * sin(t1 + t2);
                float z_calc = -d; //la herramienta se extiende hacia abajo
                
                // Si el punto está cerca (tolerancia:0.5 y 0.2), lo consideramos válido--> la tolerancia es para el margen de error
                //usamos fabs para sacar el valor absoluto del un numero float
                if (fabs(x - x_calc) < 0.5 && fabs(y - y_calc) < 0.5 && fabs(z - z_calc) < 0.2)
                    return true;
            }
        }
    }
    return false;
}

// Calcula la cinemática inversa si el punto es válido
//debo usar los float* th1_deg para los dos angulos para poder retornar ambos valores --> Usar punteros
bool cinematicaInversa(float x, float y, float z,float* th1_deg, float* th2_deg) { //le cambio la defincion de la fn a bool porque voy a retornar los valores con punteros--> si fuera un solo valor lo retornaba con la fn tipo float
    float D = (x*x + y*y - r1*r1 - r2*r2) / (2 * r1 * r2);

    //verificamos esto para que la raiz sea real y no imaginaria
    if (D < -1 || D > 1) {
        printf("No se puede calcular la cinemática inversa.\n");
        return false; //valor de error --> debo retornar algo por ser tipo float 
    }

    float th2 = atan2(sqrt(1 - D*D), D);
    float th1 = atan2(y, x) - atan2(r2 * sin(th2), r1 + r2 * cos(th2));
    float d3 = -z;

    // Convertimos a grados
    *th1_deg = th1 * 180.0 / PI; //no las tengo que declarar porque vienen de la fn como punteros
    *th2_deg = th2 * 180.0 / PI;

    printf("Ángulos obtenidos:\n");
    printf("th1 = %.2f°\n", *th1_deg );
    printf("th2 = %.2f°\n", *th2_deg);
    printf("d3 = %.2f cm\n", d3);

    return true; //devolvemos el valor de th2 y th1 en grados para poder convertirlos a --> se retornan con punteros porque c no permite mas de un valor de restorno
}

//para la cinematica directa ahora debo convertir los ticks del encoder a grados para calcular las coordenadas
float ticks_to_degrees_encoder(int32_t ticks_CD) {
    const int CPR = 64;
    const float Gear_Ratio = 50;
    float ticks_per_revolution = CPR * Gear_Ratio;
    return (ticks_CD * 360.0f) / ticks_per_revolution;
}

//ingresan como parametro de la fn los ticks actuales de cada encoder 
bool Cinematica_Directa(float* x_actual, float* y_actual, float* z_actual){
    // Obtener los ticks directamente desde los objetos motor
    int32_t encoder1_ticks = motor1.get_ticks();
    int32_t encoder2_ticks = motor2.get_ticks();
    //convierto los ticks a grados
    float th1_deg_CD= ticks_to_degrees_encoder(encoder1_ticks);
    float th2_deg_CD= ticks_to_degrees_encoder(encoder2_ticks);

    //debo convertir a radianes los angulos para poder trabajar con las fucniones de math
    float th1_rad= th1_deg_CD *PI/180.0;
    float th2_rad= th2_deg_CD *PI/180.0;

    //Calculo de la cinematica directa
    *x_actual = r1 * cos(th1_rad) + r2 * cos(th1_rad + th2_rad);
    *y_actual = r1 * sin(th1_rad) + r2 * sin(th1_rad + th2_rad);
    *z_actual = 0; //Por ahora no hay herramienta
    return true; //uso booleano porque debo volver tres valores
}

//el home va a ser tocar ambos finales de carrera por un lado
void Volver_home(){
    printf("iniciando retorno al home\n");
    //mover el motor2 hasta que llegue al final de carrera 4
    while(gpio_get(Fc4_PIN)==1){ //mientras el final de carrera no este presionado siga moviendose--> lee el estado logico del pin y luego compara con uno
        motor2.set_motor(25); //quiero que vaya al 25% de la velocidad 
        printf("ticks: %d\n", motor2.get_ticks());
        sleep_ms(10); //para evitar sobrecargas
    }
    
    motor2.set_motor(0);;//Apaga el motor 

}


int main(){

    // Initialize stdio
    stdio_init_all(); //Inicializar la comunicacion USB

    float x, y, z;
    sleep_ms(10000); //espera para abrir el monitor 

    //----------------------------------------------------
    //Finales de carrera
    //Final de carrera 1 
    // Initialize the GPIO pin
    gpio_init(Fc1_PIN);
    // Set the GPIO pin to input
    gpio_set_dir(Fc1_PIN, GPIO_IN); //entrada --> Pulsador
    // Enable the pull-up resistor
    gpio_pull_up(Fc1_PIN); // un pull up para conecatarlo a tierra

    //Final de carrera 2 
    // Initialize the GPIO pin
    gpio_init(Fc2_PIN);
    // Set the GPIO pin to input
    gpio_set_dir(Fc2_PIN, GPIO_IN); //entrada --> Pulsador
    // Enable the pull-up resistor
    gpio_pull_up(Fc2_PIN); //un pull up 

    //Final de carrera 3 
    // Initialize the GPIO pin
    gpio_init(Fc3_PIN);
    // Set the GPIO pin to input
    gpio_set_dir(Fc3_PIN, GPIO_IN); //entrada --> Pulsador
    // Enable the pull-up resistor
    gpio_pull_up(Fc3_PIN); //un pull down 

    //Final de carrera 4 
    // Initialize the GPIO pin
    gpio_init(Fc4_PIN);
    // Set the GPIO pin to input
    gpio_set_dir(Fc4_PIN, GPIO_IN); //entrada --> Pulsador
    // Enable the pull-up resistor
    gpio_pull_up(Fc4_PIN); //un pull down 

    //Habilitacion Driver
    gpio_init(Habi_PIN);
    gpio_set_dir(Habi_PIN, GPIO_OUT);
    gpio_put(Habi_PIN, 1); //le mando un 1 para activar el driver
     
    while (true) {

        printf("Ingrese las coordenadas deseadas para el EF X Y Z (separadas por espacios) \n o -999 si desea retornar al home: \n");
       // Leer 3 números flotantes desde consola
       if (scanf("%f %f %f", &x, &y, &z) == 3) { //entra solo si lee 3 valores float
          //verificamos si quiere volver al home 
          if (x==-999 && y==-999 && z==-999){
            Volver_home();
            continue; //siga el codigo
          }
          printf("Coordenadas recibidas: X=%.2f, Y=%.2f, Z=%.2f\n", x, y, z);

        //verificamos que las coordenadas esten en el workspace
        if (estaEnWorkspace(x, y, z)) {
        printf("Coordenadas válidas dentro del workspace.\n");
        float th1_deg,th2_deg;
        cinematicaInversa(x, y, z,&th1_deg,&th2_deg);

        int32_t ticks2= degrees_to_ticks_encoder(th2_deg); //convertimos el angulo a ticks
        int32_t ticks1= degrees_to_ticks_encoder(th1_deg); //convertimos el angulo a ticks
        printf("th1 en ticks: %ld\n",ticks1); 
        printf("th2 en ticks: %ld\n",ticks2); 

        
        //para hacer mover el motor hasta llegar a los ticks 
        //==Encoder2===///
        int32_t ticks_actuales_encoder2 = motor2.get_ticks();
        int32_t ticks_objetivo_encoder2 = ticks2;

         //==Encoder1===///
        int32_t ticks_actuales_encoder1 = motor1.get_ticks();
        int32_t ticks_objetivo_encoder1 = ticks1;

        // Mover motor2 hasta alcanzar ticks deseados 
        //actualizar la informacion actual del encoder
        ticks_actuales_encoder2=motor2.get_ticks();
        if (ticks_actuales_encoder2 < ticks_objetivo_encoder2) {
            //se elige la direccion segun la comparacion de ticks--> angulos
            motor2.set_motor(25); // gira en sentido horario
            printf("Ticks actuales: %d\n", motor2.get_ticks());
            while (motor2.get_ticks() < ticks_objetivo_encoder2) {
                if ((gpio_get(Fc4_PIN) == 0 ) ) {  //si toca algun final de carrera que apague el motor uno O el otro (or)
                    motor2.set_motor(0); //apague el motor inmediatamente
                    printf("¡Final de carrera activado! Motor detenido.\n");

                    //printf("Ticks actuales encoder 2: %ld\n",ticks_actuales_encoder2);
                    //printf("Ticks actuales encoder 1: %ld\n",ticks_actuales_encoder1);
                    break; //sale del bucle de mov
                } 
                tight_loop_contents(); // mantiene el bucle eficiente
            } 
            motor2.set_motor(0); //si no se activo el final de carera, se apaga al final

        } else if (ticks_actuales_encoder2 > ticks_objetivo_encoder2) {
            motor2.set_motor(-25); // gira en el otro sentido
            while (motor2.get_ticks() > ticks_objetivo_encoder2) {
                if ((gpio_get(Fc3_PIN) == 0 )) {  //si toca algun final de carrera que apague el motor uno O el otro (or)
                    sleep_ms(10); //delay antirrebotes 
                    motor2.set_motor(0); //apague el motor inmediatamente
                    break; //sale del bucle de mov
                }
                tight_loop_contents(); // mantiene el bucle eficiente
            }
            motor2.set_motor(0);
        }

        // Mover motor1 hasta alcanzar ticks deseados 
        //actualizar la informacion actual del encoder
        ticks_actuales_encoder1=motor1.get_ticks();
        if (ticks_actuales_encoder1 < ticks_objetivo_encoder1) {
            //se elige la direccion segun el signo de th2 
            motor1.set_motor(25); // gira en sentido horario
            while (motor1.get_ticks() < ticks_objetivo_encoder1) {
                if ((gpio_get(Fc1_PIN) == 0 )) {  //si toca el final de carrera y quiere seguir girando en la misma diereccion
                    motor1.set_motor(0); //apague el motor inmediatamente
                    printf("¡Final de carrera activado! Motor detenido.\n");
                    // printf("Ticks actuales encoder 2: %ld\n",ticks_actuales_encoder2);
                    // printf("Ticks actuales encoder 1: %ld\n",ticks_actuales_encoder1);
                    break; //sale del bucle de mov
                } 
                tight_loop_contents(); // mantiene el bucle eficiente
            } 
            motor1.set_motor(0); //si no se activo el final de carera, se apaga al final

        } else if (ticks_actuales_encoder1 > ticks_objetivo_encoder1) {
            motor1.set_motor(-25); // gira en el otro sentido
            while (motor1.get_ticks() > ticks_objetivo_encoder1) {
                if ( (gpio_get(Fc2_PIN) == 0)) {  //si toca el final de carrera y quiere seguir girando en la misma diereccion
                    motor1.set_motor(0); //apague el motor inmediatamente
                    break; //sale del bucle de mov
                }
                tight_loop_contents(); // mantiene el bucle eficiente
            }
            motor1.set_motor(0);
        }

        //ya tenemos la posicion deseada ahora calculemos la precision y exactitud
        float x_actual, y_actual,z_actual;
        Cinematica_Directa(&x_actual,&y_actual,&z_actual);
        float error_x = fabs(x-x_actual); //fabs para el valor absoluto de un numero decimal
        float error_y = fabs(y-y_actual);
        float error_z = fabs(z-z_actual);
        float error_total=sqrt(error_x*error_x+error_y*error_y+error_z*error_z);
        printf("Error en X: %.2f \n", error_x);
        printf("Error en Y: %.2f \n", error_y);
        printf("Error en Z: %.2f \n", error_z);
        printf("Error total (Euclidiano): %.2f \n", error_total);


        } else {
        printf("Las coordenadas están fuera del workspace.\n");
        }
        }
       else {
        printf("Entrada inválida. Intenta de nuevo.\n");

        int c ; 
        while((c=getchar()) != '\n' && c!= EOF); //getchat leer un caracter input que entra por consola despues del scanf y se esta guardando en la variable c
       }
        sleep_ms(500); //pequeña pausa para evitar el spam del monitor serial
    
    }
    // Return 0 to indicate success
    return 0;
}