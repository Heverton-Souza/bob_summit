#include "FuzzyLogic.h"


//Classe lógica Fuzzy 
FuzzyLogic::FuzzyLogic() {

  //Valores limites que os motores aceitam como pwm
  minOutput = -255; 
  maxOutput = 255;

  // Saídas "cruas"
  for (int i = 0; i < 5; i++) {
    outputLevelsLeft[i]  = 0;  
    outputLevelsRight[i] = 0;
  }
}

// Função publica para alterar o range dos motores
void FuzzyLogic::setOutputRange(float minOut, float maxOut) {
  minOutput = minOut;
  maxOutput = maxOut;
}


// Função publica para alterar as saídas dos motores
void FuzzyLogic::setOutputLevels(float left[5], float right[5]) {
  for (int i = 0; i < 5; i++) {
    outputLevelsLeft[i]  = left[i];
    outputLevelsRight[i] = right[i];
  }
}


//Função principal, é ela quem vai ser chamada para fazer o controle
MotorOutputs FuzzyLogic::compute(float error) {

  //Primeiro faz o ajuste do erro, para corrigir mudança de ângulo negativo
  if (error > 180)
  {
      error -= 360;
  }
  else if (error < -180)
  {
      error += 360;
  }


  // Faz o cálculo dos graus de pertinência para cada função (fuzzyficação)
  float muNL = NegativeLarge(error);
  float muNS = NegativeSmall(error);
  float muZE = Zero(error);
  float muPS = PositiveSmall(error);
  float muPL = PositiveLarge(error);


  // Faz a defuzzyficação, como as regras de inferência são uma relação direta entre a pertinência e a saída elas não são aplicadas aqui 
  float pwmLeft  = defuzzify(muNL, muNS, muZE, muPS, muPL, outputLevelsLeft);
  float pwmRight = defuzzify(muNL, muNS, muZE, muPS, muPL, outputLevelsRight);


  //Cria uma saída que é o valor calculado do pwm de entrada e de saída
  MotorOutputs out = { pwmLeft, pwmRight };
  return out;
}


//Função de defuzzyficação, faz o somatório dos valores pelo peso e divide pelo somatório dos pesos: Média ponderada, centróide
float FuzzyLogic::defuzzify(float muNL, float muNS, float muZE, float muPS, float muPL, int* levels) {
  float mus[5] = { muNL, muNS, muZE, muPS, muPL }; //cria um vetor com cada um dos graus de pertinência

  float somaNum = 0, somaDen = 0;
  for (int i = 0; i < 5; i++) {
    somaNum += mus[i] * levels[i];
    somaDen += mus[i];
  }

  if (somaDen == 0) return 0;
  return constrain(somaNum / somaDen, minOutput, maxOutput);
}


//Funções de pertinência do problema
float FuzzyLogic::NegativeLarge(float x) { return ramp(x, -90, 0); }
float FuzzyLogic::NegativeSmall(float x) { return triangular(x, -90, -45, 0); }
float FuzzyLogic::Zero(float x) { return triangular(x, -90, 0, 90); }
float FuzzyLogic::PositiveSmall(float x) { return triangular(x, 0, 45, 90); }
float FuzzyLogic::PositiveLarge(float x) { return ramp(x, 90, 0); }


// Funções de pertinência "Base"

float FuzzyLogic::triangular(float x, float vertice_esquerdo, float altura, float vertice_direito) {
  if (vertice_esquerdo == vertice_direito && altura == vertice_direito) return 0.0; // caso inválido
  if (x <= vertice_esquerdo || x >= vertice_direito) return 0.0;
  else if (x == altura) return 1.0;
  else if (x > vertice_esquerdo && x < altura) return (altura - vertice_esquerdo == 0) ? 0 : (x - vertice_esquerdo) / (altura - vertice_esquerdo);
  else return (vertice_direito - altura == 0) ? 0 : (vertice_direito - x) / (vertice_direito - altura);
}

float FuzzyLogic::ramp(float x, float altura, float base) {
  if (altura == base) return 0.0; // caso inválido
  if (altura < base) { //ramp decrescente
    if (x <= altura) return 1.0;
    else if (x >= base) return 0.0;
    else return  (base - x) / (base - altura);
  }
  else {
    if (x >= altura) return 1.0;
    else if (x <= base) return 0.0;
    else return  (x - base) / (altura - base);
  }
}
