#pragma once
namespace d2 {
enum class LieResult {idle,running,completed,aborted,cancelled};
inline const char* lie_result_name(LieResult r){
    switch(r){case LieResult::running:return "Running";case LieResult::completed:return "Completed";
        case LieResult::aborted:return "Aborted";case LieResult::cancelled:return "Cancelled";default:return "Idle";}
}
}
