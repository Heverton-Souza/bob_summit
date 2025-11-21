/********************************************************************
 * File: FuzzyLogic.h
 *
 * Description: Biblioteca para fazer o controle utilizando Lógica Fuzzy
 *
 *  Dependencies: None
 * - Arduino.h
 * 
 * Created by: Júlia Ribeiro Baptista – 09 17, 2025
 ********************************************************************/

#ifndef FUZZYLOGIC_H
#define FUZZYLOGIC_H

#include <Arduino.h>

struct MotorOutputs {
      float left;
      float right;
    };

class FuzzyLogic {
  public:
    FuzzyLogic();

    /**
    * @brief Função principal que faz o Controle Fuzzy
    *
    * @param parametro Recebe por entrada o erro que vai ser tratado.
    * @return Recebe como saída um struct com o PWM do motor esquerdo e do motor direito.
    */
    MotorOutputs compute(float error);


    /**
    * @brief Configura o valor máximo e mínimo de saída de PWM
    *
    * @param parametro Recebe por entrada valor máximo e mínimo desejado
    * @return None
    */
    void setOutputRange(float minOutput, float maxOutput);

    /**
    * @brief Função para configurar as saídas desejadas para as funções de defuzzyficação
    *
    * @param parametro Recebe os parâmetros desejados para a função de defuzzyficação.
    * @return None
    */
    void setOutputLevels(float left[5], float right[5]);

  private:
    float minOutput, maxOutput;
    int outputLevelsRight[5], outputLevelsLeft[5];
    
    // Funções base de pertinência
    float triangular(float x, float vertice_esquerdo, float altura, float vertice_direito);
    float ramp(float x, float altura, float base);

    // Funções de Fuzzyficação
    float NegativeLarge(float x); // Negative Large
    float NegativeSmall(float x); // Negative Small
    float Zero(float x); // Zero
    float PositiveSmall(float x); // Positive Small
    float PositiveLarge(float x); // Positive Large

    // Defuzzyficação (centroide)
    float defuzzify(float muNL, float muNS, float muZE, float muPS, float muPL, int *levels);
};

#endif
