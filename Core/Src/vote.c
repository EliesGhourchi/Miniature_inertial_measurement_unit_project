
#include <stdbool.h>
#include <math.h>
#include "vote.h"
#include "main.h"
extern RTC_HandleTypeDef hrtc;


bool initFaite = false;
int nbrDeReleve =0;


/**************Calculs***************/

float mediane3(float a, float b, float c){
    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

float moyenne(float a, float b){
    return (a+b)/2;
}

/* Roulis : angle circulaire, +180 et -180 sont le meme angle */
static float wrap180(float a){
    while(a >  180.0f) a -= 360.0f;
    while(a < -180.0f) a += 360.0f;
    return a;
}

/* ecart de roulis par le chemin court */
static float ecartRoulisAbs(float a, float b){
    return fabsf(wrap180(a - b));
}

/* moyenne et mediane de roulis : calculees autour de a, puis repliees */
static float moyenneRoulis(float a, float b){
    return wrap180(a + wrap180(b - a) / 2);
}

static float medianeRoulis(float a, float b, float c){
    return wrap180(mediane3(a, a + wrap180(b - a), a + wrap180(c - a)));
}


/******************Detections********************/
void detecSaut(Capteur capteurs[NBR_CAPTER]){
	if(initFaite== false){
		for(int i=0;i<NBR_CAPTER;i++){
			capteurs[i].roulisPrecedent=capteurs[i].angleRoulis;
			capteurs[i].tangagePrecedent=capteurs[i].angleTangage;
		}
		initFaite=true;
	}else{
		for(int i=0;i<NBR_CAPTER;i++){
			if(capteurs[i].exclu){continue;}	// deja exclu : on garde sa cause
			if((ecartRoulisAbs(capteurs[i].roulisPrecedent,capteurs[i].angleRoulis)>15 ||
					fabsf(capteurs[i].tangagePrecedent-capteurs[i].angleTangage)>15) && capteurs[i].capteurSuspect==false){ // le saut est suspect une premiere fois
				capteurs[i].capteurSuspect=true;
			}else if((ecartRoulisAbs(capteurs[i].roulisPrecedent,capteurs[i].angleRoulis)>15 ||
						fabsf(capteurs[i].tangagePrecedent-capteurs[i].angleTangage)>15) && capteurs[i].capteurSuspect==true){ // le saut est suspect une deuxiemme fois de suite
				capteurs[i].exclu=true;
				capteurs[i].fault=FAULT_RANGE;				
			}else{ // rien de suspect
				capteurs[i].roulisPrecedent=capteurs[i].angleRoulis;
				capteurs[i].tangagePrecedent=capteurs[i].angleTangage;
				capteurs[i].capteurSuspect=false;
			}
		}
	}
}

void detecErreurCapteur(Resultat resultat, Capteur capteurs[NBR_CAPTER]){
	if(resultat.etat!=ETAT_NOMINAL){return;}
	for(int i =0; i<NBR_CAPTER;i++){
		if(capteurs[i].exclu){continue;}
		if(ecartRoulisAbs(resultat.angleRoulis,capteurs[i].angleRoulis)>5 || fabsf(resultat.angleTangage-capteurs[i].angleTangage)>5){
			capteurs[i].erreurCapteurs+=1;
			if(capteurs[i].erreurCapteurs>=NBR_CYCLES_RELEVE_ERR){
				capteurs[i].exclu=true;
				capteurs[i].fault=FAULT_MISCOMPARE;	
			}
		}else{
			capteurs[i].erreurCapteurs=0;
		}
	}
}

void derive(Resultat resultat, Capteur capteurs[NBR_CAPTER]){
	if(resultat.etat!=ETAT_NOMINAL){return;}	//fonctionnement en etat nominal
	if(nbrDeReleve<300){nbrDeReleve++;}			//pour incrementer jusqu'a 300
	float ecartRoulis=0;
	float ecartTangage=0;

	for(int i =0; i<NBR_CAPTER;i++){
		if(capteurs[i].exclu){continue;}
		ecartRoulis = ecartRoulisAbs(resultat.angleRoulis, capteurs[i].angleRoulis);
		capteurs[i].moyRoulis = capteurs[i].moyRoulis + (ecartRoulis - capteurs[i].moyRoulis) / nbrDeReleve;
		ecartTangage = fabsf(resultat.angleTangage - capteurs[i].angleTangage);
		capteurs[i].moyTangage = capteurs[i].moyTangage + (ecartTangage - capteurs[i].moyTangage) / nbrDeReleve;
		if((capteurs[i].moyRoulis>2||capteurs[i].moyTangage>2) && nbrDeReleve>NBR_CYCLES_RELEVE_DERIVE ){  //au moins 1s de relevé
			capteurs[i].exclu=true;
			capteurs[i].fault=FAULT_MISCOMPARE;	
		}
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
		r.angleRoulis  = medianeRoulis(capteurs[CapterValid[0]].angleRoulis,capteurs[CapterValid[1]].angleRoulis,capteurs[CapterValid[2]].angleRoulis);
		r.angleTangage = mediane3(capteurs[CapterValid[0]].angleTangage,capteurs[CapterValid[1]].angleTangage,capteurs[CapterValid[2]].angleTangage);
	//etat degradé
	}else if(NbCapterValid==NBR_CAPTER-1){
		r.etat=ETAT_DEGRADE;
		//difference entre les 2 derniers capteurs >5°
		if(ecartRoulisAbs(capteurs[CapterValid[0]].angleRoulis,capteurs[CapterValid[1]].angleRoulis) > 5 || fabsf(capteurs[CapterValid[0]].angleTangage-capteurs[CapterValid[1]].angleTangage) > 5){
			r.etat=ETAT_DESACCORD;
		}
		r.angleRoulis  = moyenneRoulis(capteurs[CapterValid[0]].angleRoulis,capteurs[CapterValid[1]].angleRoulis);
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
		HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1 + i+NBR_CAPTER, c[i].fault);

	}
}


void rExclusionRTC(Capteur c[NBR_CAPTER]){
	for(int i =0;i<NBR_CAPTER;i++){
		c[i].exclu=HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1 + i); //hrtc structure du type RTC_HandleTypeDef et RTC_BKP_DR1 le registre de sauvgarde.
		c[i].fault=HAL_RTCEx_BKUPRead(&hrtc, RTC_BKP_DR1 + i+NBR_CAPTER); //hrtc structure du type RTC_HandleTypeDef et RTC_BKP_DR1 le registre de sauvgarde.
	}
}


/*************Tare**************/

void tareCapteurs(Capteur c[NBR_CAPTER]){
	for(int i=0; i<NBR_CAPTER;i++ ){
		c[i].angleTangage -=c[i].tareTangage;
		c[i].angleRoulis = wrap180(c[i].angleRoulis - c[i].tareRoulis);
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
void callibrationCapteur(Capteur c[NBR_CAPTER]){
		for(int i=0; i<NBR_CAPTER;i++ ){
		c[i].tareTangage = c[i].tareTangage/NBR_RELEVE_INIT;
		c[i].tareRoulis = c[i].tareRoulis/NBR_RELEVE_INIT;
	}
}


/****************sortie****************/
void outVote(Resultat r, voter_out_t *v){
	v->att.roll=r.angleRoulis;
	v->att.pitch=r.angleTangage;
	switch (r.etat)
	{
	case ETAT_NOMINAL:
		v->status=VOTER_NOMINAL;
		break;
	case ETAT_DEGRADE:
		v->status=VOTER_DEGRADED;
		break;
	case ETAT_DESACCORD:
		v->status=VOTER_DISAGREE;
		break;
	case ETAT_NON_GARANTI:
		v->status=VOTER_UNMONITORED;	
		break;
	default:
		v->status=VOTER_INVALID;
		break;
	}
	if(r.etat == ETAT_INVALIDE ||r.etat == ETAT_DESACCORD){
		v->displayable = false;
	}else{
		v->displayable = true;
	}
}

void remplirVoter(Resultat r, Capteur c[NBR_CAPTER], voter_t *v,Etat *etatPrecedent){
	v->excluded_mask=0;
	for(int i =0; i<NBR_CAPTER;i++){
		v->excluded_mask+=c[i].exclu<<i;
		v->cause[i]=c[i].fault;

	}
	if(r.etat!=ETAT_NOMINAL && r.etat!=*etatPrecedent){
		v->alert=true;
	}
	*etatPrecedent=r.etat;
}

void reintegrerCapteurs(Capteur c[]){

	for(int i =0; i<NBR_CAPTER;i++){
		c[i].exclu=false;
		c[i].fault=FAULT_NONE;
		c[i].capteurSuspect=false;
		c[i].moyRoulis=0;
		c[i].moyTangage=0;
		c[i].erreurCapteurs=0;
	}
	nbrDeReleve=0;
	initFaite=false;
}