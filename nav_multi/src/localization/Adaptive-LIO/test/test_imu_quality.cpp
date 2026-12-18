#include "algo/imu_odom_predictor.h"
#include "apps/imu_diagnostics.h"
#include <iostream>
#include <stdexcept>
using namespace zjloc;
void require(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
IMU sample(double t){return IMU(t,Vec3d(.2,-.1,.3),Vec3d(.1,.2,9.8));}

void test_diagnostic_fields() {
    ImuQualityGate gate;
    auto imu = sample(10.0);
    require(gate.Process(imu) == ImuQualityGate::Decision::Forward, "diagnostic anchor");
    ImuDiagnosticSample event;
    event.raw_stamp = 10.060;
    event.last_raw_stamp = 10.055;
    event.last_accepted_stamp = gate.LastAcceptedStamp();
    event.receive_dt_ms = 6.0;
    event.consecutive_drops = 11;
    imu = sample(event.raw_stamp);
    require(gate.Process(imu, true) == ImuQualityGate::Decision::Drop, "diagnostic isolated outlier");
    event.RecordQuality(imu.quality_);
    auto fields = event.Format(.05);
    require(fields.find("type=FORWARD_GAP") != std::string::npos, "diagnostic forward direction");
    require(fields.find("raw_dt_ms=5.000 accepted_dt_ms=60.000") != std::string::npos, "diagnostic separates raw and accepted gaps");
    require(fields.find("receive_dt_ms=6.000 max_gap_ms=50.000 threshold_ms=50.000 excess_ms=10.000") != std::string::npos,
            "diagnostic gap threshold and excess");
    require(fields.find("consecutive_drops=11 reason=8") != std::string::npos, "diagnostic drop count and reason");
    require(gate.LastAcceptedStamp() == 10.0, "isolated outlier changed the diagnostic watermark");

    event.raw_stamp = 8.8;
    imu = sample(event.raw_stamp);
    gate.Process(imu, true);
    event.RecordQuality(imu.quality_);
    fields = event.Format(.05);
    require(fields.find("type=BACKWARD_JUMP") != std::string::npos, "diagnostic rollback direction");
    require(fields.find("threshold_ms=1000.000 excess_ms=200.000") != std::string::npos, "diagnostic rollback threshold and excess");

    event = ImuDiagnosticSample{};
    event.reasons = ImuQuality::NonFinite;
    fields = event.Format(.05);
    require(fields.find("type=NONFINITE_STAMP raw_stamp=n/a last_raw_stamp=n/a last_accepted_stamp=n/a") != std::string::npos,
            "diagnostic missing samples and invalid stamp");
}

int main(){try {
    test_diagnostic_fields();
    using Decision=ImuQualityGate::Decision;
    ImuQualityOptions options;options.gyro_limit=Vec3d::Constant(2);options.accel_limit=Vec3d::Constant(20);
    ImuQualityGate no_hold(options);auto s=sample(1.);require(no_hold.Process(s)==Decision::Forward,"healthy");
    s=sample(1.005);s.gyro_.x()=1.95;require(no_hold.Process(s)==Decision::Fault,"default saturation didn't stop");
    require(s.quality_.saturation_mask==1 && !(s.quality_.valid_mask&1),"single-axis mask");
    s=sample(1.01);require(no_hold.Process(s)==Decision::Fault,"fault not latched");
    ImuQualityGate nonfinite(options);s=sample(1);nonfinite.Process(s);s=sample(1.005);s.acce_.y()=NAN;
    require(nonfinite.Process(s)==Decision::Fault,"nonfinite no hold");
    ImuQualityGate timing(options);s=sample(2);timing.Process(s);s=sample(2);require(timing.Process(s)==Decision::Drop,"duplicate");
    s=sample(1.99);require(timing.Process(s)==Decision::Drop,"minor reorder");
    s=sample(.5);require(timing.Process(s)==Decision::Fault,"clock reset");
    ImuQualityGate gap(options);s=sample(1);gap.Process(s);s=sample(1.051);require(gap.Process(s)==Decision::Fault,"gap");
    ImuQualityGate outlier(options);s=sample(1);outlier.Process(s);
    s=sample(2);require(outlier.Process(s,true)==Decision::Drop && s.quality_.reasons==ImuQuality::TimeFault &&
        !outlier.Faulted(),"isolated bad timestamp was not deferred");
    s=sample(1.01);require(outlier.Process(s)==Decision::Forward,"isolated outlier moved the accepted watermark");
    s=sample(2);require(outlier.Process(s,true)==Decision::Drop,"second isolated outlier was not deferred");
    s=sample(2.005);require(outlier.Process(s)==Decision::Fault && outlier.Faulted(),"persistent clock jump was accepted");
    ImuQualityGate rollback(options);s=sample(10);rollback.Process(s);
    s=sample(1);require(rollback.Process(s,true)==Decision::Drop && !rollback.Faulted(),"isolated rollback was not deferred");
    s=sample(10.01);require(rollback.Process(s)==Decision::Forward,"isolated rollback moved the accepted watermark");
    ImuQualityGate bad_stamp(options);s=sample(NAN);require(bad_stamp.Process(s)==Decision::Fault,"NaN time");
    s=sample(1);require(bad_stamp.Process(s)==Decision::Fault,"NaN time fault not latched");
    options.hold_seconds=.025;options.recovery_samples=2;
    ImuQualityGate gate(options);std::vector<IMU> sequence;
    for(int i=0;i<=6;++i){s=sample(1+i*.005);if(i==1||i==2)s.gyro_.x()=2.;
        require(gate.Process(s)==Decision::Forward,"finite hold/recovery");sequence.push_back(s);}
    require(sequence[1].quality_.held_mask==1 && sequence[1].gyro_.x()==.2,"axis substitution");
    require(sequence[3].quality_.degraded && !sequence[4].quality_.degraded,"recovery hysteresis");
    require(sequence[4].quality_.gyro_noise_scale.isOnes(),"healthy base noise not restored");
    ESKFD inner;inner.SetInitialTime(1.);const auto initial=inner.ExportSnapshot();
    require(PropagateInterval(inner,sequence[0],sequence[1],1.005),"hold propagation");
    require(PropagateInterval(inner,sequence[1],sequence[2],1.007),"degraded boundary interpolation");
    const auto anchor=inner.ExportSnapshot();
    for(int i=2;i<=6;++i)require(PropagateInterval(inner,sequence[i-1],sequence[i],sequence[i].timestamp_),"inner remainder");
    ImuOdomPredictor replay(2,2);for(const auto& imu:sequence)replay.Append(imu);
    require(replay.Submit({anchor,1,1.007,Vec3d::Constant(1e-5)}),"late degraded anchor");replay.Advance();
    require(replay.Publishable(),"replay invalid");
    require((inner.GetNominalState().p_-replay.Snapshot().nav.p_).norm()<1e-12,"degraded p replay mismatch");
    require((inner.ExportSnapshot().covariance-replay.Snapshot().covariance).norm()<1e-12,"degraded P replay mismatch");
    require((inner.ExportSnapshot().process_noise-initial.process_noise).norm()==0,"hold poisoned Q");
    ESKFD healthy;healthy.RestoreSnapshot(initial);for(int i=1;i<=6;++i){auto a=sample(sequence[i-1].timestamp_),b=sample(sequence[i].timestamp_);PropagateInterval(healthy,a,b,b.timestamp_);}
    require(inner.ExportSnapshot().covariance(6,6)>healthy.ExportSnapshot().covariance(6,6),"held gyro uncertainty not increased");
    auto merged=MergeImuQuality(sequence[2].quality_,sequence[3].quality_);
    require(merged.held_mask==1 && merged.gyro_noise_scale.x()==100,"interval silently healthy");
    ESKFD raw_gap;raw_gap.SetInitialTime(1);require(!PropagateInterval(raw_gap,sample(1),sample(1.2),1.005),"partial boundary hides raw gap");
    ImuQualityGate expired(options);s=sample(1);expired.Process(s);
    for(int i=1;i<=5;++i){s=sample(1+i*.005);s.gyro_.x()=2;require(expired.Process(s)==Decision::Forward,"premature hold expiry");}
    s=sample(1.030);s.gyro_.x()=2;require(expired.Process(s)==Decision::Fault,"unbounded hold");
    ImuQualityGate uninitialized(options);s=sample(1);s.acce_.z()=30;
    require(uninitialized.Process(s)==Decision::Fault,"hold before healthy reference");
    std::cout<<"PASS saturation axes, NaN, timing/reset/gap, fault diagnostics, default stop, bounded hold/recovery, interval quality union, late replay state/P equality, Q restoration\n";
} catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
