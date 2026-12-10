#ifndef VOTE_H
#define VOTE_H

#include <stdbool.h>
#include "voter.h"
#include "bmi160.h"
#include "attitude.h"
#include "main.h"
#define NBR_CAPTER 3
#define NBR_RELEVE_INIT 100
#define NBR_CYCLES_RELEVE_ERR 10
#define NBR_CYCLES_RELEVE_DERIVE 100

typedef enum {
	ETAT_NOMINAL,
	ETAT_DEGRADE,
	ETAT_DESACCORD,
	ETAT_NON_GARANTI,
	ETAT_INVALIDE,
} Etat;

typedef struct{
	float angleTangage;
	float angleRoulis;
	Etat etat;
}Resultat;

typedef struct {
	float angleRoulis;
	float angleTangage;
	float tareTangage;
	float tareRoulis;
	fault_t fault;
	float moyTangage;
	float moyRoulis;
	float roulisPrecedent;
	float tangagePrecedent;
	int erreurCapteurs;
	BMI160_Device device;
	AttitudeFilter filtre;
	I2C_HandleTypeDef * bus;
	bool capteurSuspect;
	bool validite;
	bool exclu;
} Capteur;


void detecErreurCapteur(Resultat resultat, Capteur capteurs[NBR_CAPTER]);
Resultat vote(Capteur capteurs[NBR_CAPTER]);
void detecSaut(Capteur capteurs[NBR_CAPTER]);
void derive(Resultat resultat, Capteur capteurs[NBR_CAPTER]);
void wExclusionRTC(Capteur c[NBR_CAPTER]);
void rExclusionRTC(Capteur c[NBR_CAPTER]);
void tareCapteurs(Capteur c[NBR_CAPTER]);
void initTare(Capteur c[NBR_CAPTER]);
void accuTareCpateurs(Capteur c[NBR_CAPTER]);
void callibrationCapteur(Capteur c[NBR_CAPTER]);
void outVote(Resultat r, voter_out_t *v);
void remplirVoter(Resultat r, Capteur c[NBR_CAPTER], voter_t *v,Etat *etatPrecedent);
void reintegrerCapteurs(Capteur c[]);



#endif
