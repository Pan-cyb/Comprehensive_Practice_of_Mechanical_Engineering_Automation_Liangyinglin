#include"InK6RSSV1.h"
#include<math.h>

void    rotz(double theta, double pMatrix[3][3]) {
    pMatrix[0][0] =     cosd(theta);
    pMatrix[0][1] =    -sind(theta);
    pMatrix[0][2] =     0;

    pMatrix[1][0] =     sind(theta);
    pMatrix[1][1] =     cosd(theta);
    pMatrix[1][2] =     0;

    pMatrix[2][0] =     0;
    pMatrix[2][1] =     0;
    pMatrix[2][2] =     1;
}

void    rotx(double theta, double pMatrix[3][3]) {
    pMatrix[0][0] =     1;
    pMatrix[0][1] =     0;
    pMatrix[0][2] =     0;

    pMatrix[1][0] =     0;
    pMatrix[1][1] =     cosd(theta);
    pMatrix[1][2] =    -sind(theta);

    pMatrix[2][0] =     0;
    pMatrix[2][1] =     sind(theta);
    pMatrix[2][2] =     cosd(theta);
}

void    roty(double theta, double pMatrix[3][3]) {
    pMatrix[0][0] =     cosd(theta);
    pMatrix[0][1] =     0;
    pMatrix[0][2] =     sind(theta);

    pMatrix[1][0] =     0;
    pMatrix[1][1] =     1;
    pMatrix[1][2] =     0;

    pMatrix[2][0] =    -sind(theta);
    pMatrix[2][1] =     0;
    pMatrix[2][2] =     cosd(theta);
}

void    TransM(double yaw, double pitch, double roll, double pMatrix[3][3]) {
    double rx[3][3];
    double ry[3][3];
    double rz[3][3];
    double temp[3][3];

    rotx(roll,  rx);
    roty(pitch, ry);
    rotz(yaw,   rz);

    //--------rotz * roty
    temp[0][0]   = rz[0][0]*ry[0][0] + rz[0][1]*ry[1][0] + rz[0][2]*ry[2][0];
    temp[1][0]   = rz[1][0]*ry[0][0] + rz[1][1]*ry[1][0] + rz[1][2]*ry[2][0];
    temp[2][0]   = rz[2][0]*ry[0][0] + rz[2][1]*ry[1][0] + rz[2][2]*ry[2][0];

    temp[0][1]   = rz[0][0]*ry[0][1] + rz[0][1]*ry[1][1] + rz[0][2]*ry[2][1];
    temp[1][1]   = rz[1][0]*ry[0][1] + rz[1][1]*ry[1][1] + rz[1][2]*ry[2][1];
    temp[2][1]   = rz[2][0]*ry[0][1] + rz[2][1]*ry[1][1] + rz[2][2]*ry[2][1];

    temp[0][2]   = rz[0][0]*ry[0][2] + rz[0][1]*ry[1][2] + rz[0][2]*ry[2][2];
    temp[1][2]   = rz[1][0]*ry[0][2] + rz[1][1]*ry[1][2] + rz[1][2]*ry[2][2];
    temp[2][2]   = rz[2][0]*ry[0][2] + rz[2][1]*ry[1][2] + rz[2][2]*ry[2][2];

    //--------(rotz * roty) * rotx
    pMatrix[0][0]   = temp[0][0]*rx[0][0] + temp[0][1]*rx[1][0] + temp[0][2]*rx[2][0];
    pMatrix[1][0]   = temp[1][0]*rx[0][0] + temp[1][1]*rx[1][0] + temp[1][2]*rx[2][0];
    pMatrix[2][0]   = temp[2][0]*rx[0][0] + temp[2][1]*rx[1][0] + temp[2][2]*rx[2][0];

    pMatrix[0][1]   = temp[0][0]*rx[0][1] + temp[0][1]*rx[1][1] + temp[0][2]*rx[2][1];
    pMatrix[1][1]   = temp[1][0]*rx[0][1] + temp[1][1]*rx[1][1] + temp[1][2]*rx[2][1];
    pMatrix[2][1]   = temp[2][0]*rx[0][1] + temp[2][1]*rx[1][1] + temp[2][2]*rx[2][1];

    pMatrix[0][2]   = temp[0][0]*rx[0][2] + temp[0][1]*rx[1][2] + temp[0][2]*rx[2][2];
    pMatrix[1][2]   = temp[1][0]*rx[0][2] + temp[1][1]*rx[1][2] + temp[1][2]*rx[2][2];
    pMatrix[2][2]   = temp[2][0]*rx[0][2] + temp[2][1]*rx[1][2] + temp[2][2]*rx[2][2];
}

void    Matrix3x3Dot3x1(double a[3][3], double b[3], double result[3]) {
    result[0]   = a[0][0]*b[0] + a[0][1]*b[1] + a[0][2]*b[2];
    result[1]   = a[1][0]*b[0] + a[1][1]*b[1] + a[1][2]*b[2];
    result[2]   = a[2][0]*b[0] + a[2][1]*b[1] + a[2][2]*b[2];
}


//double  ThetaM1, ThetaM2, ThetaM3, ThetaM4, ThetaM5, ThetaM6;
/*
void    ParamCalculate(void){
    double  RVector[3] = {0, R, 0};
    double  rVector[3] = {0, r, 0};
    double  temp1M[3][3], temp2M[3][3];

    double  Cr1[3], Cr2[3], Cr3[3], Cr4[3], Cr5[3], Cr6[3];
    double  AR1[3], AR2[3], AR3[3], AR4[3], AR5[3], AR6[3];


    //------------------------------Cr--------------------
    rotz(-THETA_C1, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr1);

    rotz(-THETA_C2, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr2);

    rotz(-THETA_C3, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr3);

    rotz(-THETA_C4, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr4);

    rotz(-THETA_C5, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr5);

    rotz(-THETA_C6, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr6);

    //------------------------------AR-------------------
    rotz(-THETA_A1, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR1);

    rotz(-THETA_A2, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR2);

    rotz(-THETA_A3, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR3);

    rotz(-THETA_A4, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR4);

    rotz(-THETA_A5, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR5);

    rotz(-THETA_A6, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR6);
}
*/

int     InK6RSS(double Px, double Py, double Pz, double yaw, double pitch, double roll, double ThetaMn[6] ) {


    double  LARVector1[3] = {-LA, R, 0};
    double  LARVector2[3] = { LA, R, 0};
    double  tempVector1[3];
    double  Eq1O, Eq1P, Eq1Q, Eq2O, Eq2P, Eq2Q, Eq3O, Eq3P, Eq3Q, Eq4O, Eq4P, Eq4Q, Eq5O, Eq5P, Eq5Q, Eq6O, Eq6P, Eq6Q;
    double  Eq1M, Eq1N, Eq1K, Eq2M, Eq2N, Eq2K, Eq3M, Eq3N, Eq3K, Eq4M, Eq4N, Eq4K, Eq5M, Eq5N, Eq5K, Eq6M, Eq6N, Eq6K;
    double  Eq1U, Eq1V, Eq1W, Eq2U, Eq2V, Eq2W, Eq3U, Eq3V, Eq3W, Eq4U, Eq4V, Eq4W, Eq5U, Eq5V, Eq5W, Eq6U, Eq6V, Eq6W;
    double  TM[3][3];
    double  temp1M[3][3], temp2M[3][3];
    double  ThetaM1_1, ThetaM1_2, ThetaM2_1, ThetaM2_2, \
            ThetaM3_1, ThetaM3_2, ThetaM4_1, ThetaM4_2, \
            ThetaM5_1, ThetaM5_2, ThetaM6_1, ThetaM6_2; \
    double  SJointAngleB, SJointAngleC;
    double  temp;
    
    double  BR1_1[3], BR1_2[3], BR2_1[3], BR2_2[3], BR3_1[3], BR3_2[3], BR4_1[3], BR4_2[3], BR5_1[3], BR5_2[3], BR6_1[3], BR6_2[3];
    double  BR1[3], BR2[3], BR3[3], BR4[3], BR5[3], BR6[3];
    double  CR1[3], CR2[3], CR3[3], CR4[3], CR5[3], CR6[3];
    double  DR1[3], DR2[3], DR3[3], DR4[3], DR5[3], DR6[3];
    
    double  RVector[3] = { 0, R, 0 };
    double  rVector[3] = { 0, r, 0 };
    //double  temp1M[3][3], temp2M[3][3];

    //---------------------------------------------- ParamCalculate --------------------------------
    double  Cr1[3], Cr2[3], Cr3[3], Cr4[3], Cr5[3], Cr6[3];
    double  AR1[3], AR2[3], AR3[3], AR4[3], AR5[3], AR6[3];

    ThetaMn[0] = -360;
    ThetaMn[1] = -360;
    ThetaMn[2] = -360;
    ThetaMn[3] = -360;
    ThetaMn[4] = -360;
    ThetaMn[5] = -360;

    //------------------------------Cr--------------------
    rotz(-THETA_C1, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr1);

    rotz(-THETA_C2, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr2);

    rotz(-THETA_C3, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr3);

    rotz(-THETA_C4, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr4);

    rotz(-THETA_C5, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr5);

    rotz(-THETA_C6, temp1M);
    Matrix3x3Dot3x1(temp1M, rVector, Cr6);

    //------------------------------AR-------------------
    rotz(-THETA_A1, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR1);

    rotz(-THETA_A2, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR2);

    rotz(-THETA_A3, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR3);

    rotz(-THETA_A4, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR4);

    rotz(-THETA_A5, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR5);

    rotz(-THETA_A6, temp1M);
    Matrix3x3Dot3x1(temp1M, RVector, AR6);

    //---------------------------------------------- ParamCalculate End --------------------------------

    TransM(yaw, pitch, roll, TM);
    //------------------------计算CR-------------------
    Matrix3x3Dot3x1(TM, Cr1, CR1);
    CR1[0]      = CR1[0] + Px;
    CR1[1]      = CR1[1] + Py;
    CR1[2]      = CR1[2] + Pz;

    Matrix3x3Dot3x1(TM, Cr2, CR2);
    CR2[0]      = CR2[0] + Px;
    CR2[1]      = CR2[1] + Py;
    CR2[2]      = CR2[2] + Pz;

    Matrix3x3Dot3x1(TM, Cr3, CR3);
    CR3[0]      = CR3[0] + Px;
    CR3[1]      = CR3[1] + Py;
    CR3[2]      = CR3[2] + Pz;

    Matrix3x3Dot3x1(TM, Cr4, CR4);
    CR4[0]      = CR4[0] + Px;
    CR4[1]      = CR4[1] + Py;
    CR4[2]      = CR4[2] + Pz;

    Matrix3x3Dot3x1(TM, Cr5, CR5);
    CR5[0]      = CR5[0] + Px;
    CR5[1]      = CR5[1] + Py;
    CR5[2]      = CR5[2] + Pz;

    Matrix3x3Dot3x1(TM, Cr6, CR6);
    CR6[0]      = CR6[0] + Px;
    CR6[1]      = CR6[1] + Py;
    CR6[2]      = CR6[2] + Pz;

    //------------------------计算DR-------------------
    Matrix3x3Dot3x1(TM, AR1, DR1);
    DR1[0]      = DR1[0] + Px;
    DR1[1]      = DR1[1] + Py;
    DR1[2]      = DR1[2] + Pz;

    Matrix3x3Dot3x1(TM, AR2, DR2);
    DR2[0]      = DR2[0] + Px;
    DR2[1]      = DR2[1] + Py;
    DR2[2]      = DR2[2] + Pz;

    Matrix3x3Dot3x1(TM, AR3, DR3);
    DR3[0]      = DR3[0] + Px;
    DR3[1]      = DR3[1] + Py;
    DR3[2]      = DR3[2] + Pz;

    Matrix3x3Dot3x1(TM, AR4, DR4);
    DR4[0]      = DR4[0] + Px;
    DR4[1]      = DR4[1] + Py;
    DR4[2]      = DR4[2] + Pz;

    Matrix3x3Dot3x1(TM, AR5, DR5);
    DR5[0]      = DR5[0] + Px;
    DR5[1]      = DR5[1] + Py;
    DR5[2]      = DR5[2] + Pz;

    Matrix3x3Dot3x1(TM, AR6, DR6);
    DR6[0]      = DR6[0] + Px;
    DR6[1]      = DR6[1] + Py;
    DR6[2]      = DR6[2] + Pz;

    //-----------------------解出  ThetaM1
    Eq1P        = -LA * cosd(-THETA_A1);
    Eq1Q        = -LA * sind(-THETA_A1);
    Eq1O        =  LA;

    Eq1M        = -R*sind(-THETA_A1) - TM[0][0]*Cr1[0] - TM[0][1]*Cr1[1] - TM[0][2]*Cr1[2] - Px;
    Eq1N        =  R*cosd(-THETA_A1) - TM[1][0]*Cr1[0] - TM[1][1]*Cr1[1] - TM[1][2]*Cr1[2] - Py;
    Eq1K        =                    - TM[2][0]*Cr1[0] - TM[2][1]*Cr1[1] - TM[2][2]*Cr1[2] - Pz;

    Eq1V        =  2*(Eq1P*Eq1M + Eq1Q*Eq1N);
    Eq1U        =  2*Eq1O*Eq1K;
    Eq1W        =  LB*LB - Eq1M*Eq1M - Eq1N*Eq1N - Eq1K*Eq1K - Eq1O*Eq1O;

    ThetaM1_1   = asind( Eq1W/sqrt(Eq1V*Eq1V + Eq1U*Eq1U) ) + atand( Eq1V/Eq1U );
    ThetaM1_2   = asind( Eq1W/sqrt(Eq1V*Eq1V + Eq1U*Eq1U) ) - atand( Eq1V/Eq1U );
    if ((isnan(ThetaM1_1) == 1) || (isnan(ThetaM1_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A1,  temp1M);
    roty(-ThetaM1_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR1_1);

    rotz(-THETA_A1,  temp1M);
    roty(-ThetaM1_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR1_2);

    //-----------------------解出  ThetaM2
    Eq2P        = -LA * cosd(-THETA_A2);
    Eq2Q        = -LA * sind(-THETA_A2);
    Eq2O        =  LA;

    Eq2M        = -R*sind(-THETA_A2) - TM[0][0]*Cr2[0] - TM[0][1]*Cr2[1] - TM[0][2]*Cr2[2] - Px;
    Eq2N        =  R*cosd(-THETA_A2) - TM[1][0]*Cr2[0] - TM[1][1]*Cr2[1] - TM[1][2]*Cr2[2] - Py;
    Eq2K        =                    - TM[2][0]*Cr2[0] - TM[2][1]*Cr2[1] - TM[2][2]*Cr2[2] - Pz;

    Eq2V        =  2*(Eq2P*Eq2M + Eq2Q*Eq2N);
    Eq2U        =  2*Eq2O*Eq2K;
    Eq2W        =  LB*LB - Eq2M*Eq2M - Eq2N*Eq2N - Eq2K*Eq2K - Eq2O*Eq2O;

    ThetaM2_1   = asind( Eq2W/sqrt(Eq2V*Eq2V + Eq2U*Eq2U) ) + atand( Eq2V/Eq2U );
    ThetaM2_2   = asind( Eq2W/sqrt(Eq2V*Eq2V + Eq2U*Eq2U) ) - atand( Eq2V/Eq2U );
    if ((isnan(ThetaM2_1) == 1) || (isnan(ThetaM2_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A2,  temp1M);
    roty(ThetaM2_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR2_1);

    rotz(-THETA_A2,  temp1M);
    roty(ThetaM2_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR2_2);

    //-----------------------解出  ThetaM3
    Eq3P        = -LA * cosd(-THETA_A3);
    Eq3Q        = -LA * sind(-THETA_A3);
    Eq3O        =  LA;

    Eq3M        = -R*sind(-THETA_A3) - TM[0][0]*Cr3[0] - TM[0][1]*Cr3[1] - TM[0][2]*Cr3[2] - Px;
    Eq3N        =  R*cosd(-THETA_A3) - TM[1][0]*Cr3[0] - TM[1][1]*Cr3[1] - TM[1][2]*Cr3[2] - Py;
    Eq3K        =                    - TM[2][0]*Cr3[0] - TM[2][1]*Cr3[1] - TM[2][2]*Cr3[2] - Pz;

    Eq3V        =  2*(Eq3P*Eq3M + Eq3Q*Eq3N);
    Eq3U        =  2*Eq3O*Eq3K;
    Eq3W        =  LB*LB - Eq3M*Eq3M - Eq3N*Eq3N - Eq3K*Eq3K - Eq3O*Eq3O;

    ThetaM3_1   = asind( Eq3W/sqrt(Eq3V*Eq3V + Eq3U*Eq3U) ) + atand( Eq3V/Eq3U );
    ThetaM3_2   = asind( Eq3W/sqrt(Eq3V*Eq3V + Eq3U*Eq3U) ) - atand( Eq3V/Eq3U );
    if ((isnan(ThetaM3_1) == 1) || (isnan(ThetaM3_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A3,  temp1M);
    roty(-ThetaM3_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR3_1);

    rotz(-THETA_A3,  temp1M);
    roty(-ThetaM3_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR3_2);

    //-----------------------解出  ThetaM4
    Eq4P        = -LA * cosd(-THETA_A4);
    Eq4Q        = -LA * sind(-THETA_A4);
    Eq4O        =  LA;

    Eq4M        = -R*sind(-THETA_A4) - TM[0][0]*Cr4[0] - TM[0][1]*Cr4[1] - TM[0][2]*Cr4[2] - Px;
    Eq4N        =  R*cosd(-THETA_A4) - TM[1][0]*Cr4[0] - TM[1][1]*Cr4[1] - TM[1][2]*Cr4[2] - Py;
    Eq4K        =                    - TM[2][0]*Cr4[0] - TM[2][1]*Cr4[1] - TM[2][2]*Cr4[2] - Pz;

    Eq4V        =  2*(Eq4P*Eq4M + Eq4Q*Eq4N);
    Eq4U        =  2*Eq4O*Eq4K;
    Eq4W        =  LB*LB - Eq4M*Eq4M - Eq4N*Eq4N - Eq4K*Eq4K - Eq4O*Eq4O;

    ThetaM4_1   = asind( Eq4W/sqrt(Eq4V*Eq4V + Eq4U*Eq4U) ) + atand( Eq4V/Eq4U );
    ThetaM4_2   = asind( Eq4W/sqrt(Eq4V*Eq4V + Eq4U*Eq4U) ) - atand( Eq4V/Eq4U );
    if ((isnan(ThetaM4_1) == 1) || (isnan(ThetaM4_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A4,  temp1M);
    roty(ThetaM4_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR4_1);

    rotz(-THETA_A4,  temp1M);
    roty(ThetaM4_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR4_2);

    //-----------------------解出  ThetaM5
    Eq5P        = -LA * cosd(-THETA_A5);
    Eq5Q        = -LA * sind(-THETA_A5);
    Eq5O        =  LA;

    Eq5M        = -R*sind(-THETA_A5) - TM[0][0]*Cr5[0] - TM[0][1]*Cr5[1] - TM[0][2]*Cr5[2] - Px;
    Eq5N        =  R*cosd(-THETA_A5) - TM[1][0]*Cr5[0] - TM[1][1]*Cr5[1] - TM[1][2]*Cr5[2] - Py;
    Eq5K        =                    - TM[2][0]*Cr5[0] - TM[2][1]*Cr5[1] - TM[2][2]*Cr5[2] - Pz;

    Eq5V        =  2*(Eq5P*Eq5M + Eq5Q*Eq5N);
    Eq5U        =  2*Eq5O*Eq5K;
    Eq5W        =  LB*LB - Eq5M*Eq5M - Eq5N*Eq5N - Eq5K*Eq5K - Eq5O*Eq5O;

    ThetaM5_1   = asind( Eq5W/sqrt(Eq5V*Eq5V + Eq5U*Eq5U) ) + atand( Eq5V/Eq5U );
    ThetaM5_2   = asind( Eq5W/sqrt(Eq5V*Eq5V + Eq5U*Eq5U) ) - atand( Eq5V/Eq5U );
    if ((isnan(ThetaM5_1) == 1) || (isnan(ThetaM5_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A5,  temp1M);
    roty(-ThetaM5_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR5_1);

    rotz(-THETA_A5,  temp1M);
    roty(-ThetaM5_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector1,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR5_2);

    //-----------------------解出  ThetaM6
    Eq6P        = -LA * cosd(-THETA_A6);
    Eq6Q        = -LA * sind(-THETA_A6);
    Eq6O        =  LA;

    Eq6M        = -R*sind(-THETA_A6) - TM[0][0]*Cr6[0] - TM[0][1]*Cr6[1] - TM[0][2]*Cr6[2] - Px;
    Eq6N        =  R*cosd(-THETA_A6) - TM[1][0]*Cr6[0] - TM[1][1]*Cr6[1] - TM[1][2]*Cr6[2] - Py;
    Eq6K        =                    - TM[2][0]*Cr6[0] - TM[2][1]*Cr6[1] - TM[2][2]*Cr6[2] - Pz;

    Eq6V        =  2*(Eq6P*Eq6M + Eq6Q*Eq6N);
    Eq6U        =  2*Eq6O*Eq6K;
    Eq6W        =  LB*LB - Eq6M*Eq6M - Eq6N*Eq6N - Eq6K*Eq6K - Eq6O*Eq6O;

    ThetaM6_1   = asind( Eq6W/sqrt(Eq6V*Eq6V + Eq6U*Eq6U) ) + atand( Eq6V/Eq6U );
    ThetaM6_2   = asind( Eq6W/sqrt(Eq6V*Eq6V + Eq6U*Eq6U) ) - atand( Eq6V/Eq6U );
    if ((isnan(ThetaM6_1) == 1) || (isnan(ThetaM6_2) == 1)) {

        return 0;
    }

    rotz(-THETA_A6,  temp1M);
    roty(ThetaM6_1, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR6_1);

    rotz(-THETA_A6,  temp1M);
    roty(ThetaM6_2, temp2M);
    Matrix3x3Dot3x1(temp2M, LARVector2,  tempVector1);
    Matrix3x3Dot3x1(temp1M, tempVector1, BR6_2);

    //---------------------------------------结果判断-------------------------------------
    

    BR1[0]      = 0;
    BR1[1]      = 0;
    BR1[2]      = 0;

    BR2[0]      = 0;
    BR2[1]      = 0;
    BR2[2]      = 0;

    BR3[0]      = 0;
    BR3[1]      = 0;
    BR3[2]      = 0;

    BR4[0]      = 0;
    BR4[1]      = 0;
    BR4[2]      = 0;

    BR5[0]      = 0;
    BR5[1]      = 0;
    BR5[2]      = 0;

    BR6[0]      = 0;
    BR6[1]      = 0;
    BR6[2]      = 0;
    //--------------------1#结果判断
    tempVector1[0]  = (CR1[0] - BR1_1[0]) * (CR1[0] - BR1_1[0]);
    tempVector1[1]  = (CR1[1] - BR1_1[1]) * (CR1[1] - BR1_1[1]);
    tempVector1[2]  = (CR1[2] - BR1_1[2]) * (CR1[2] - BR1_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM1_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM1_1) ){
        BR1[0]  = BR1_1[0];
        BR1[1]  = BR1_1[1];
        BR1[2]  = BR1_1[2];
        ThetaMn[0] = ThetaM1_1;
    }
    tempVector1[0]  = (CR1[0] - BR1_2[0]) * (CR1[0] - BR1_2[0]);
    tempVector1[1]  = (CR1[1] - BR1_2[1]) * (CR1[1] - BR1_2[1]);
    tempVector1[2]  = (CR1[2] - BR1_2[2]) * (CR1[2] - BR1_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM1_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM1_2) ){
        BR1[0]  = BR1_2[0];
        BR1[1]  = BR1_2[1];
        BR1[2]  = BR1_2[2];
        ThetaMn[0] = ThetaM1_2;
    }

    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[0]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[0]) || \
        (isnan(BR1[0])==true) || (isnan(BR1[1])==true) || (isnan(BR1[2])==true) ) {//判断结果是否为虚数

        return 0;
    }

    SJointAngleB    = acosd( (AR1[0]*(CR1[0]-BR1[0]) + AR1[1]*(CR1[1]-BR1[1]) + AR1[2]*(CR1[2]-BR1[2])) / \
                             (sqrt(AR1[0]*AR1[0] + AR1[1]*AR1[1] + AR1[2]*AR1[2]) * sqrt((CR1[0]-BR1[0])*(CR1[0]-BR1[0]) + (CR1[1]-BR1[1])*(CR1[1]-BR1[1]) + (CR1[2]-BR1[2])*(CR1[2]-BR1[2])) ) );

    SJointAngleC    = acosd( ((DR1[0]-Px)*(CR1[0]-BR1[0]) + (DR1[1]-Py)*(CR1[1]-BR1[1]) + (DR1[2]-Pz)*(CR1[2]-BR1[2])) / \
                             (sqrt( (DR1[0]-Px)*(DR1[0]-Px) + (DR1[1]-Py)*(DR1[1]-Py) + (DR1[2]-Pz)*(DR1[2]-Pz) )*sqrt( (CR1[0]-BR1[0])*(CR1[0]-BR1[0]) + (CR1[1]-BR1[1])*(CR1[1]-BR1[1]) + (CR1[2]-BR1[2])*(CR1[2]-BR1[2]) )));

    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }

    //--------------------2#结果判断
    tempVector1[0]  = (CR2[0] - BR2_1[0]) * (CR2[0] - BR2_1[0]);
    tempVector1[1]  = (CR2[1] - BR2_1[1]) * (CR2[1] - BR2_1[1]);
    tempVector1[2]  = (CR2[2] - BR2_1[2]) * (CR2[2] - BR2_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM2_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM2_1) ){
        BR2[0]  = BR2_1[0];
        BR2[1]  = BR2_1[1];
        BR2[2]  = BR2_1[2];
        ThetaMn[1] = ThetaM2_1;
    }
    
    tempVector1[0]  = (CR2[0] - BR2_2[0]) * (CR2[0] - BR2_2[0]);
    tempVector1[1]  = (CR2[1] - BR2_2[1]) * (CR2[1] - BR2_2[1]);
    tempVector1[2]  = (CR2[2] - BR2_2[2]) * (CR2[2] - BR2_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM2_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM2_2) ){
        BR2[0]  = BR2_2[0];
        BR2[1]  = BR2_2[1];
        BR2[2]  = BR2_2[2];
        ThetaMn[1] = ThetaM2_2;        
    }
    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[1]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[1]) || \
        (isnan(BR2[0])==true) || (isnan(BR2[1])==true) || (isnan(BR2[2])==true) ) {//判断结果是否为虚数

        return 0;
    }

    SJointAngleB    = acosd( (AR2[0]*(CR2[0]-BR2[0]) + AR2[1]*(CR2[1]-BR2[1]) + AR2[2]*(CR2[2]-BR2[2])) / \
                             (sqrt(AR2[0]*AR2[0] + AR2[1]*AR2[1] + AR2[2]*AR2[2]) * sqrt((CR2[0]-BR2[0])*(CR2[0]-BR2[0]) + (CR2[1]-BR2[1])*(CR2[1]-BR2[1]) + (CR2[2]-BR2[2])*(CR2[2]-BR2[2])) ) );
    SJointAngleC    = acosd( ((DR2[0]-Px)*(CR2[0]-BR2[0]) + (DR2[1]-Py)*(CR2[1]-BR2[1]) + (DR2[2]-Pz)*(CR2[2]-BR2[2])) / \
                             (sqrt( (DR2[0]-Px)*(DR2[0]-Px) + (DR2[1]-Py)*(DR2[1]-Py) + (DR2[2]-Pz)*(DR2[2]-Pz) )*sqrt( (CR2[0]-BR2[0])*(CR2[0]-BR2[0]) + (CR2[1]-BR2[1])*(CR2[1]-BR2[1]) + (CR2[2]-BR2[2])*(CR2[2]-BR2[2]) )));
    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }
    //--------------------3#结果判断
    tempVector1[0]  = (CR3[0] - BR3_1[0]) * (CR3[0] - BR3_1[0]);
    tempVector1[1]  = (CR3[1] - BR3_1[1]) * (CR3[1] - BR3_1[1]);
    tempVector1[2]  = (CR3[2] - BR3_1[2]) * (CR3[2] - BR3_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM3_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM3_1) ){
        BR3[0]  = BR3_1[0];
        BR3[1]  = BR3_1[1];
        BR3[2]  = BR3_1[2];
        ThetaMn[2] = ThetaM3_1;
    }
    tempVector1[0]  = (CR3[0] - BR3_2[0]) * (CR3[0] - BR3_2[0]);
    tempVector1[1]  = (CR3[1] - BR3_2[1]) * (CR3[1] - BR3_2[1]);
    tempVector1[2]  = (CR3[2] - BR3_2[2]) * (CR3[2] - BR3_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM3_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM3_2) ){
        BR3[0]  = BR3_2[0];
        BR3[1]  = BR3_2[1];
        BR3[2]  = BR3_2[2];
        ThetaMn[2] = ThetaM3_2;
    }
    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[2]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[2]) || \
        (isnan(BR3[0])==true) || (isnan(BR3[1])==true) || (isnan(BR3[2])==true) ) {//判断结果是否为虚数

        return 0;
    }
    SJointAngleB    = acosd( (AR3[0]*(CR3[0]-BR3[0]) + AR3[1]*(CR3[1]-BR3[1]) + AR3[2]*(CR3[2]-BR3[2])) / \
                             (sqrt(AR3[0]*AR3[0] + AR3[1]*AR3[1] + AR3[2]*AR3[2]) * sqrt((CR3[0]-BR3[0])*(CR3[0]-BR3[0]) + (CR3[1]-BR3[1])*(CR3[1]-BR3[1]) + (CR3[2]-BR3[2])*(CR3[2]-BR3[2])) ) );
    SJointAngleC    = acosd( ((DR3[0]-Px)*(CR3[0]-BR3[0]) + (DR3[1]-Py)*(CR3[1]-BR3[1]) + (DR3[2]-Pz)*(CR3[2]-BR3[2])) / \
                             (sqrt( (DR3[0]-Px)*(DR3[0]-Px) + (DR3[1]-Py)*(DR3[1]-Py) + (DR3[2]-Pz)*(DR3[2]-Pz) )*sqrt( (CR3[0]-BR3[0])*(CR3[0]-BR3[0]) + (CR3[1]-BR3[1])*(CR3[1]-BR3[1]) + (CR3[2]-BR3[2])*(CR3[2]-BR3[2]) )));
    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }

    //--------------------4#结果判断
    tempVector1[0]  = (CR4[0] - BR4_1[0]) * (CR4[0] - BR4_1[0]);
    tempVector1[1]  = (CR4[1] - BR4_1[1]) * (CR4[1] - BR4_1[1]);
    tempVector1[2]  = (CR4[2] - BR4_1[2]) * (CR4[2] - BR4_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM4_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM4_1) ){
        BR4[0]  = BR4_1[0];
        BR4[1]  = BR4_1[1];
        BR4[2]  = BR4_1[2];
        ThetaMn[3] = ThetaM4_1;
    }
    tempVector1[0]  = (CR4[0] - BR4_2[0]) * (CR4[0] - BR4_2[0]);
    tempVector1[1]  = (CR4[1] - BR4_2[1]) * (CR4[1] - BR4_2[1]);
    tempVector1[2]  = (CR4[2] - BR4_2[2]) * (CR4[2] - BR4_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);    
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM4_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM4_2) ){
        BR4[0]  = BR4_2[0];
        BR4[1]  = BR4_2[1];
        BR4[2]  = BR4_2[2];
        ThetaMn[3] = ThetaM4_2;
    }
    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[3]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[3]) || \
        (isnan(BR4[0])==true) || (isnan(BR4[1])==true) || (isnan(BR4[2])==true) ) {//判断结果是否为虚数

        return 0;
    }
    SJointAngleB    = acosd( (AR4[0]*(CR4[0]-BR4[0]) + AR4[1]*(CR4[1]-BR4[1]) + AR4[2]*(CR4[2]-BR4[2])) / \
                             (sqrt(AR4[0]*AR4[0] + AR4[1]*AR4[1] + AR4[2]*AR4[2]) * sqrt((CR4[0]-BR4[0])*(CR4[0]-BR4[0]) + (CR4[1]-BR4[1])*(CR4[1]-BR4[1]) + (CR4[2]-BR4[2])*(CR4[2]-BR4[2])) ) );
    SJointAngleC    = acosd( ((DR4[0]-Px)*(CR4[0]-BR4[0]) + (DR4[1]-Py)*(CR4[1]-BR4[1]) + (DR4[2]-Pz)*(CR4[2]-BR4[2])) / \
                             (sqrt( (DR4[0]-Px)*(DR4[0]-Px) + (DR4[1]-Py)*(DR4[1]-Py) + (DR4[2]-Pz)*(DR4[2]-Pz) )*sqrt( (CR4[0]-BR4[0])*(CR4[0]-BR4[0]) + (CR4[1]-BR4[1])*(CR4[1]-BR4[1]) + (CR4[2]-BR4[2])*(CR4[2]-BR4[2]) )));
    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }

    //--------------------5#结果判断
    tempVector1[0]  = (CR5[0] - BR5_1[0]) * (CR5[0] - BR5_1[0]);
    tempVector1[1]  = (CR5[1] - BR5_1[1]) * (CR5[1] - BR5_1[1]);
    tempVector1[2]  = (CR5[2] - BR5_1[2]) * (CR5[2] - BR5_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM5_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM5_1) ){
        BR5[0]  = BR5_1[0];
        BR5[1]  = BR5_1[1];
        BR5[2]  = BR5_1[2];
        ThetaMn[4] = ThetaM5_1;
    }
    tempVector1[0]  = (CR5[0] - BR5_2[0]) * (CR5[0] - BR5_2[0]);
    tempVector1[1]  = (CR5[1] - BR5_2[1]) * (CR5[1] - BR5_2[1]);
    tempVector1[2]  = (CR5[2] - BR5_2[2]) * (CR5[2] - BR5_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM5_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM5_2) ){
        BR5[0]  = BR5_2[0];
        BR5[1]  = BR5_2[1];
        BR5[2]  = BR5_2[2];
        ThetaMn[4] = ThetaM5_2;
    }
    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[4]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[4]) || \
        (isnan(BR5[0])==true) || (isnan(BR5[1])==true) || (isnan(BR5[2])==true) ) {//判断结果是否为虚数

        return 0;
    }
    SJointAngleB    = acosd( (AR5[0]*(CR5[0]-BR5[0]) + AR5[1]*(CR5[1]-BR5[1]) + AR5[2]*(CR5[2]-BR5[2])) / \
                             (sqrt(AR5[0]*AR5[0] + AR5[1]*AR5[1] + AR5[2]*AR5[2]) * sqrt((CR5[0]-BR5[0])*(CR5[0]-BR5[0]) + (CR5[1]-BR5[1])*(CR5[1]-BR5[1]) + (CR5[2]-BR5[2])*(CR5[2]-BR5[2])) ) );
    SJointAngleC    = acosd( ((DR5[0]-Px)*(CR5[0]-BR5[0]) + (DR5[1]-Py)*(CR5[1]-BR5[1]) + (DR5[2]-Pz)*(CR5[2]-BR5[2])) / \
                             (sqrt( (DR5[0]-Px)*(DR5[0]-Px) + (DR5[1]-Py)*(DR5[1]-Py) + (DR5[2]-Pz)*(DR5[2]-Pz) )*sqrt( (CR5[0]-BR5[0])*(CR5[0]-BR5[0]) + (CR5[1]-BR5[1])*(CR5[1]-BR5[1]) + (CR5[2]-BR5[2])*(CR5[2]-BR5[2]) )));
    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }

    //--------------------6#结果判断
    tempVector1[0]  = (CR6[0] - BR6_1[0]) * (CR6[0] - BR6_1[0]);
    tempVector1[1]  = (CR6[1] - BR6_1[1]) * (CR6[1] - BR6_1[1]);
    tempVector1[2]  = (CR6[2] - BR6_1[2]) * (CR6[2] - BR6_1[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM6_1) && (MOTOR_RANGE_LIMIT_MAX>ThetaM6_1) ){
        BR6[0]  = BR6_1[0];
        BR6[1]  = BR6_1[1];
        BR6[2]  = BR6_1[2];
        ThetaMn[5] = ThetaM6_1;
    }
    tempVector1[0]  = (CR6[0] - BR6_2[0]) * (CR6[0] - BR6_2[0]);
    tempVector1[1]  = (CR6[1] - BR6_2[1]) * (CR6[1] - BR6_2[1]);
    tempVector1[2]  = (CR6[2] - BR6_2[2]) * (CR6[2] - BR6_2[2]);
    temp        = sqrt(tempVector1[0]+tempVector1[1]+tempVector1[2]);
    temp        = labs(temp-LB);
    if( (temp<ERROR_TOR) && (MOTOR_RANGE_LIMIT_MIN<ThetaM6_2) && (MOTOR_RANGE_LIMIT_MAX>ThetaM6_2)){
        BR6[0]  = BR6_2[0];
        BR6[1]  = BR6_2[1];
        BR6[2]  = BR6_2[2];
        ThetaMn[5] = ThetaM6_2;
    }
    if( (MOTOR_RANGE_LIMIT_MIN>ThetaMn[5]) || (MOTOR_RANGE_LIMIT_MAX<ThetaMn[5]) || \
        (isnan(BR6[0])==true) || (isnan(BR6[1])==true) || (isnan(BR6[2])==true) ) {//判断结果是否为虚数

        return 0;
    }
    SJointAngleB    = acosd( (AR6[0]*(CR6[0]-BR6[0]) + AR6[1]*(CR6[1]-BR6[1]) + AR6[2]*(CR6[2]-BR6[2])) / \
                             (sqrt(AR6[0]*AR6[0] + AR6[1]*AR6[1] + AR6[2]*AR6[2]) * sqrt((CR6[0]-BR6[0])*(CR6[0]-BR6[0]) + (CR6[1]-BR6[1])*(CR6[1]-BR6[1]) + (CR6[2]-BR6[2])*(CR6[2]-BR6[2])) ) );
    SJointAngleC    = acosd( ((DR6[0]-Px)*(CR6[0]-BR6[0]) + (DR6[1]-Py)*(CR6[1]-BR6[1]) + (DR6[2]-Pz)*(CR6[2]-BR6[2])) / \
                             (sqrt( (DR6[0]-Px)*(DR6[0]-Px) + (DR6[1]-Py)*(DR6[1]-Py) + (DR6[2]-Pz)*(DR6[2]-Pz) )*sqrt( (CR6[0]-BR6[0])*(CR6[0]-BR6[0]) + (CR6[1]-BR6[1])*(CR6[1]-BR6[1]) + (CR6[2]-BR6[2])*(CR6[2]-BR6[2]) )));
    if( ((90-SJOINT_ANGLE_MAX)<SJointAngleB) && (SJointAngleB<(90+SJOINT_ANGLE_MAX)) && \
        ((90-SJOINT_ANGLE_MAX)<SJointAngleC) && (SJointAngleC<(90+SJOINT_ANGLE_MAX)) && \
        (isnan(SJointAngleB)==false) && (isnan(SJointAngleC)==false) ){

    } else{

        return 0;
    }

    return 1;
}


















