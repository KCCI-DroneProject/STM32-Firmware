#pragma once

/* 수평 보정 쿼터니언(w, x, y, z). 기체 좌표를 보드 좌표로 돌린다. 1, 0, 0, 0이면 보정 없음.
   대시보드의 수평 보정 버튼이 ctrl level 결과로 이 파일을 다시 쓴다. 다시 빌드해 플래시해야 부팅 때 적용된다. */
// 보드 기울기 roll -0.27 deg, pitch 0.47 deg
#define K_LEVEL_TRIM_W 0.999989f
#define K_LEVEL_TRIM_X 0.002374f
#define K_LEVEL_TRIM_Y -0.004092f
#define K_LEVEL_TRIM_Z 0.000000f
