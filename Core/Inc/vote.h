#ifndef VOTE_H
#define VOTE_H

#include <stdbool.h>
#define NBR_CAPTER 3
#define NBR_RELEVE_INIT 100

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
void capteurTare(Capteur c[NBR_CAPTER]);
#endif
