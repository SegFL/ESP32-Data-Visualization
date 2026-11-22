#ifndef ADCDATA_H
#define ADCDATA_H

// Definición del tipo de datos ADCData
struct ADCData {
    int pin;
    float busVoltage_V;
    union {
        float shuntVoltage_mV;   // solo válido durante la lectura del sensor
        float actuatorDuty_pct;  // duty aplicado [%] al enviar; -1 = sin actuador
    };
    float current_mA;
    float power_mW;
    unsigned long timestampMillis;
    unsigned long timestampDate;
};

#endif // ADCDATA_H
