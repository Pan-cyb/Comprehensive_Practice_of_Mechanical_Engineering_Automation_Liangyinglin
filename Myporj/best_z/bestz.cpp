#include "InK6RSSV1.h"
#include <stdio.h>
#include <math.h>

// ---------------------------
// 结果结构体
// ---------------------------
typedef struct
{
    double bestPz;               // 最优高度
    double bestSymmetricAngle;   // 最大对称角度 alpha, 即 pitch/roll 都可在 [-alpha, alpha]
    int    bestReachableCount;   // 可达点数量

    double bestPitchSingleAxis;  // 在 roll=0 时，pitch 单轴最大对称角
    double bestRollSingleAxis;   // 在 pitch=0 时，roll 单轴最大对称角
} BestPzResult;


// ---------------------------
// 判断某个位姿是否可达
// 只是对 InK6RSS 做一层薄封装
// ---------------------------
static int IsPoseReachable(double pz, double pitch, double roll)
{
    double theta[6];
    return InK6RSS(0.0, 0.0, pz, 0.0, pitch, roll, theta);
}


// ---------------------------
// 判断在某个 z 下，整个正方形区域是否都可达：
// pitch in [-alpha, alpha]
// roll  in [-alpha, alpha]
// ---------------------------
static int IsSymmetricSquareReachable(double pz,
                                      double alpha,
                                      double angleStep)
{
    double pitch, roll;

    for (pitch = -alpha; pitch <= alpha + 1e-9; pitch += angleStep)
    {
        for (roll = -alpha; roll <= alpha + 1e-9; roll += angleStep)
        {
            if (!IsPoseReachable(pz, pitch, roll))
            {
                return 0;
            }
        }
    }
    return 1;
}


// ---------------------------
// 计算某个 z 下最大的对称 pitch/roll 控制范围
// 即找最大的 alpha，使得
// pitch ∈ [-alpha, alpha]
// roll  ∈ [-alpha, alpha]
// 整个区域都可达
// ---------------------------
static double FindSymmetricTiltLimitAtZ(double pz,
                                        double alphaMaxTest,
                                        double alphaStep,
                                        double gridStep)
{
    double alpha;
    double bestAlpha = 0.0;

    for (alpha = 0.0; alpha <= alphaMaxTest + 1e-9; alpha += alphaStep)
    {
        if (IsSymmetricSquareReachable(pz, alpha, gridStep))
        {
            bestAlpha = alpha;
        }
        else
        {
            // 一旦失败，后面通常也不会更好
            break;
        }
    }

    return bestAlpha;
}


// ---------------------------
// 求单轴最大对称 pitch 范围（roll=0）
// 返回最大的 alpha，使得 pitch ∈ [-alpha, alpha] 都可达
// ---------------------------
static double FindSingleAxisPitchLimitAtZ(double pz,
                                          double alphaMaxTest,
                                          double alphaStep)
{
    double alpha, pitch;

    for (alpha = 0.0; alpha <= alphaMaxTest + 1e-9; alpha += alphaStep)
    {
        for (pitch = -alpha; pitch <= alpha + 1e-9; pitch += alphaStep)
        {
            if (!IsPoseReachable(pz, pitch, 0.0))
            {
                return alpha - alphaStep;
            }
        }
    }

    return alphaMaxTest;
}


// ---------------------------
// 求单轴最大对称 roll 范围（pitch=0）
// 返回最大的 alpha，使得 roll ∈ [-alpha, alpha] 都可达
// ---------------------------
static double FindSingleAxisRollLimitAtZ(double pz,
                                         double alphaMaxTest,
                                         double alphaStep)
{
    double alpha, roll;

    for (alpha = 0.0; alpha <= alphaMaxTest + 1e-9; alpha += alphaStep)
    {
        for (roll = -alpha; roll <= alpha + 1e-9; roll += alphaStep)
        {
            if (!IsPoseReachable(pz, 0.0, roll))
            {
                return alpha - alphaStep;
            }
        }
    }

    return alphaMaxTest;
}


// ---------------------------
// 统计某个 z 下 pitch/roll 平面内的可达点数量
// 这个值越大，说明整体工作空间越大
// ---------------------------
static int CountReachablePointsAtZ(double pz,
                                   double pitchMin, double pitchMax,
                                   double rollMin,  double rollMax,
                                   double step)
{
    int count = 0;
    double pitch, roll;

    for (pitch = pitchMin; pitch <= pitchMax + 1e-9; pitch += step)
    {
        for (roll = rollMin; roll <= rollMax + 1e-9; roll += step)
        {
            if (IsPoseReachable(pz, pitch, roll))
            {
                count++;
            }
        }
    }

    return count;
}


// ---------------------------
// 搜索最佳 z
// 策略：以“最大对称 pitch/roll 正方形范围”为主指标
// 若相同，则比较可达点数量
// ---------------------------
BestPzResult FindBestPz(double pzMin,
                        double pzMax,
                        double pzStep,
                        double alphaMaxTest,
                        double alphaStep,
                        double gridStep,
                        double countRange)
{
    BestPzResult best;
    best.bestPz = pzMin;
    best.bestSymmetricAngle = -1.0;
    best.bestReachableCount = -1;
    best.bestPitchSingleAxis = 0.0;
    best.bestRollSingleAxis  = 0.0;

    double pz;
    for (pz = pzMin; pz <= pzMax + 1e-9; pz += pzStep)
    {
        double symAlpha = FindSymmetricTiltLimitAtZ(pz, alphaMaxTest, alphaStep, gridStep);
        double pitchMax = FindSingleAxisPitchLimitAtZ(pz, alphaMaxTest, alphaStep);
        double rollMax  = FindSingleAxisRollLimitAtZ(pz, alphaMaxTest, alphaStep);

        int reachableCount = CountReachablePointsAtZ(
            pz,
            -countRange, countRange,
            -countRange, countRange,
            gridStep
        );

        // 打印每个 z 的结果，方便你直接看
        printf("Pz = %8.3f | Sym = %6.2f deg | Pitch = %6.2f deg | Roll = %6.2f deg | ReachableCount = %d\n",
               pz, symAlpha, pitchMax, rollMax, reachableCount);

        if (symAlpha > best.bestSymmetricAngle)
        {
            best.bestPz = pz;
            best.bestSymmetricAngle = symAlpha;
            best.bestReachableCount = reachableCount;
            best.bestPitchSingleAxis = pitchMax;
            best.bestRollSingleAxis  = rollMax;
        }
        else if (fabs(symAlpha - best.bestSymmetricAngle) < 1e-9)
        {
            // 若对称范围相同，则选可达点更多的
            if (reachableCount > best.bestReachableCount)
            {
                best.bestPz = pz;
                best.bestSymmetricAngle = symAlpha;
                best.bestReachableCount = reachableCount;
                best.bestPitchSingleAxis = pitchMax;
                best.bestRollSingleAxis  = rollMax;
            }
        }
    }

    return best;
}


// ---------------------------
// 示例 main
// 你可以单独编译测试，也可以把内容挪到你自己的工程入口里
// ---------------------------
int main(void)
{
    // 这些参数你可以按你的机构尺寸稍微改
    // 单位要和 InK6RSS 里 Pz 一致（通常是 mm）
    double pzMin = 60.0;
    double pzMax = 180.0;
    double pzStep = 1.0;

    // 最大测试倾角（单位：度）
    double alphaMaxTest = 20.0;

    // alphaStep：搜索对称范围时的步长，越小越精细，但越慢
    double alphaStep = 0.5;

    // gridStep：在 pitch-roll 网格里判定整块区域是否可达时的步长
    double gridStep = 0.5;

    // 用于统计二维工作空间面积时的范围
    double countRange = 20.0;

    BestPzResult result = FindBestPz(
        pzMin,
        pzMax,
        pzStep,
        alphaMaxTest,
        alphaStep,
        gridStep,
        countRange
    );

    printf("\n================ FINAL RESULT ================\n");
    printf("Best Pz                = %.3f\n", result.bestPz);
    printf("Best Symmetric Angle   = %.2f deg\n", result.bestSymmetricAngle);
    printf("Best Single-Axis Pitch = %.2f deg\n", result.bestPitchSingleAxis);
    printf("Best Single-Axis Roll  = %.2f deg\n", result.bestRollSingleAxis);
    printf("Reachable Count        = %d\n", result.bestReachableCount);
    printf("=============================================\n");

    return 0;
}