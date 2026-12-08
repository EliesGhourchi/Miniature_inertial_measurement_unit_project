
#include <stdbool.h>
#include <math.h>
#include "vote.h"
#include "main.h"
extern RTC_HandleTypeDef hrtc;

int erreurCapteurs[NBR_CAPTER]={0};
float roulisPrecedent[NBR_CAPTER]={0};
float tangagePrecedent[NBR_CAPTER]={0};
bool initFaite = false;
bool capteurSuspect[NBR_CAPTER]={false,false,false};
int nbrDeReleve =0;
float moyTangage[NBR_CAPTER]={0};
float moyRoulis[NBR_CAPTER]={0};

/**************Calculs***************/

float mediane3(float a, float b, float c){
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

float moyenne(float a, float b){
    return (a+b)/2;
}


/******************Detections********************/
void detecSaut(Capteur capteurs[NBR_CAPTER]){
	if(initFaite== false){
		for(int i=0;i<NBR_CAPTER;i++){
			roulisPrecedent[i]=capteurs[i].angleRoulis;
			tangagePrecedent[i]=capteurs[i].angleTangage;
		}
		initFaite=true;
	}else{
		for(int i=0;i<NBR_CAPTER;i++){
			if((fabsf(roulisPrecedent[i]-capteurs[i].angleRoulis)>15 ||
					fabsf(tangagePrecedent[i]-capteurs[i].angleTangage)>15) && capteurSuspect[i]==false){ // le saut est suspect une premiere fois
				capteurSuspect[i]=true;
			}else if((fabsf(roulisPrecedent[i]-capteurs[i].angleRoulis)>15 ||
						fabsf(tangagePrecedent[i]-capteurs[i].angleTangage)>15) && capteurSuspect[i]==true){ // le saut est suspect une deuxiemme fois de suite
				capteurs[i].exclu=true;
			}else{ // rien de suspect
				roulisPrecedent[i]=capteurs[i].angleRoulis;
				tangagePrecedent[i]=capteurs[i].angleTangage;
				capteurSuspect[i]=false;
			}
		}
	}
}

void detecErreurCapteur(Resultat resultat, Capteur capteurs[NBR_CAPTER]){
	if(resultat.etat!=ETAT_NOMINAL){return;}
	for(int i =0; i<NBR_CAPTER;i++){
		if(fabsf(resultat.angleRoulis-capteurs[i].angleRoulis)>5 || fabsf(resultat.angleTangage-capteurs[i].angleTangage)>5){
			erreurCapteurs[i]+=1;
			if(erreurCapteurs[i]>=10){
				capteurs[i].exclu=true;
			}
		}else{
			erreurCapteurs[i]=0;
		}
	}
}

void derive(Resultat resultat, Capteur capteurs[NBR_CAPTER]){
	if(resultat.etat!=ETAT_NOMINAL){return;}	//fonctionnement en etat nominal
	if(nbrDeReleve<300){nbrDeReleve++;}			//pour incrementer jusqu'a 300
	float ecartRoulis=0;
	float ecartTangage=0;

	for(int i =0; i<NBR_CAPTER;i++){
		ecartRoulis = fabsf(resultat.angleRoulis - capteurs[i].angleRoulis);
		moyRoulis[i] = moyRoulis[i] + (ecartRoulis - moyRoulis[i]) / nbrDeReleve;
		ecartTangage = fabsf(resultat.angleTangage - capteurs[i].angleTangage);
		moyTangage[i] = moyTangage[i] + (ecartTangage - moyTangage[i]) / nbrDeReleve;
		if((moyRoulis[i]>2||moyTangage[i]>2) && nbrDeReleve>100 ){capteurs[i].exclu=true;} //au moins 1s de relevé
	}
}

/********************Vote*******************/
Resultat vote(Capteur capteurs[3]){
	int NbCapterValid = 0;
	int CapterValid[NBR_CAPTER]={0};
	Resultat r;

	for(int i=0; i<NBR_CAPTER;i++){
		if(capteurs[i].validite == true && capteurs[i].exclu == false){
			CapterValid[NbCapterValid]=i;
			NbCapterValid++;
		}
	}
	//etat nominal
	if(NbCapterValid==NBR_CAPTER){
		r.etat=ETAT_NOMINAL;
		r.angleRoulis  = mediane3(capteurs[CapterValid[0]].angleRoulis,capteurs[CapterValid[1]].angleRoulis,capteurs[CapterValid[2]].angleRoulis);
		r.angleTangage = mediane3(capteurs[CapterValid[0]].angleTangage,capteurs[CapterValid[1]].angleTangage,capteurs[CapterValid[2]].angleTangage);
	//etat degradé
	}else if(NbCapterValid==NBR_CAPTER-1){
		r.etat=ETAT_DEGRADE;
		//difference entre les 2 derniers capteurs >5°
		if(fabsf(capteurs[CapterValid[0]].angleRoulis-capteurs[CapterValid[1]].angleRoulis) > 5 || fabsf(capteurs[CapterValid[0]].angleTangage-capteurs[CapterValid[1]].angleTangage) > 5){
			r.etat=ETAT_DESACCORD;
		}
		r.angleRoulis  = moyenne(capteurs[CapterValid[0]].angleRoulis,capteurs[CapterValid[1]].angleRoulis);
		r.angleTangage = moyenne(capteurs[CapterValid[0]].angleTangage,capteurs[CapterValid[1]].angleTangage);
	//un seul capteur restant
	}else{
		r.etat=ETAT_NON_GARANTI;
		r.angleRoulis  = capteurs[CapterValid[0]].angleRoulis;
		r.angleTangage = capteurs[CapterValid[0]].angleTangage;
	}
	// plus aucun capteur ne fonctionne (I2C)
	if(NbCapterValid==0){r.etat=ETAT_INVALIDE;}

	return r;
}

/******************Exclusions********************/
void wExclusionRTC(Capteur c[NBR_CAPTER]){
	for(int i =0;i<NBR_CAPTER;i++){
		HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1 + i, c[i].exclu);
	}
}


void rExclusionRTC(Capteur c[NBR_CAPTER]){
	for(int i =0;i<NBR_CAPTER;i++){
		c[i].exclu=HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1 + i); //hrtc structure du type RTC_HandleTypeDef et RTC_BKP_DR1 le registre de sauvgarde.
	}
}


/*************Tare**************/

void tareCapteurs(Capteur c[NBR_CAPTER]){
	for(int i=0; i<NBR_CAPTER;i++ ){
		c[i].angleTangage -=c[i].tareTangage;
		c[i].angleRoulis -= c[i].tareRoulis;
	}
}

void initTare(Capteur c[NBR_CAPTER]){
	for(int i = 0; i<NBR_CAPTER; i++){
		c[i].tareTangage= 	0;
		c[i].tareRoulis= 	0;
	}
}

void accuTareCpateurs(Capteur c[NBR_CAPTER]){
	for(int i = 0; i<NBR_CAPTER; i++){
		c[i].tareTangage+= 	c[i].angleTangage;
		c[i].tareRoulis+= 	c[i].angleRoulis;
	}
}
void capteurTare(Capteur c[NBR_CAPTER]){
		for(int i=0; i<NBR_CAPTER;i++ ){
		c[i].tareTangage = c[i].tareTangage/NBR_RELEVE_INIT;
		c[i].tareRoulis = c[i].tareRoulis/NBR_RELEVE_INIT;
	}
}