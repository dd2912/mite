// Copyright (c) 2026 University of Massachusetts Amherst. See LICENSE.
// Local homography search using MITE's sign and gradient histograms.
#include "mite/PlanarTracker.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <map>
#include <limits>
#include <stdexcept>
#include <opencv2/imgproc.hpp>

namespace mite {
namespace planar_detail {
using Key = std::array<int,6>; // turn, stretch x, stretch y, symmetric shear, perspective x,y
constexpr int R = mite::MiteTracker::kPatchRadius, W=2*R+1, P=W*W, B=64, N=191;
constexpr int DX[]={0,-1,0,1,-1,1,-1,0,1}, DY[]={0,-1,-1,-1,0,0,1,1,1};
constexpr int AT[3][3]={{1,2,3},{4,0,5},{6,7,8}};

struct Gradient {
    std::array<unsigned char,P> labels;
    std::array<uint16_t,B> counts{};
    uint64_t last_used=0;
    double sum=0;
};
struct Joint {
    std::array<uint16_t,3*B> counts{};
    static_assert(P <= UINT16_MAX && N <= UINT8_MAX);
    double sum=0;
};
// A given absolute translation sees the same event image for every shape.
struct Shift {
    std::array<unsigned char,P> positive{}, negative{}, status{};
    std::array<int,3> events{};
    double sum=0;
    std::vector<Joint> joints;
};

} // namespace planar_detail
using namespace planar_detail;

class PlanarTrack {
    cv::Size sensor;
    cv::Mat patch;
    mite::TrackState pos;
    std::array<double,P+1> xlog{};
    int count=0;
    std::array<mite::Event,N> buffer{};
    int head=0,filled=0;
    bool fresh=true;
    Key key{};
    Gradient initial;
    std::map<Key,Gradient> cache;
    uint64_t generation=0;
    cv::Mat warped,gx,gy;
    std::vector<Key> deltas;
    std::vector<const Gradient*> refs;
    std::array<std::unique_ptr<Shift>,9> shifts;
    PlanarOptions options;
    PlanarStatistics stats;
    int previous_move=0;
    int64_t previous_move_us=0;
    unsigned since_search=0;
    // Two cascaded low-pass filters of the center, stored relative to the
    // held position. Advance analytically between event times.
    cv::Point2d lag1{}, lag2{}, prediction{};
    int64_t filter_time_us=0;

    void updatePrediction(int64_t t) {
        if (!options.prediction_cost || !previous_move) return;
        const double age = double(t-filter_time_us)/options.motion_time_us;
        filter_time_us=t;
        const double decay = std::exp(-age);
        lag2 = (lag2 + lag1*age)*decay;
        lag1 *= decay;
        prediction = lag1*2.0 - lag2;
    }

    // Use the ordinary 11 MITE candidates between joint 8-axis searches.
    // Every expansion replays the exact 191-event ring, including repeated signs.
    void resizeSearch(bool wide) {
        refs.resize(wide ? deltas.size() : 3);
        for (int i=0;i<9;++i)
            shifts[i]->joints.resize((wide || i==0) ? refs.size() : 1);
        prepare();
        if (filled==N) rebuild();
    }

    double penalty(int i, const Key& step, int64_t t) const {
        double cost = i ? options.move_cost : 0.0;
        if (i && previous_move && t-previous_move_us<=options.reversal_window_us) {
            // Only penalize the component reversing the last accepted displacement.
            int dot = DX[i]*DX[previous_move]+DY[i]*DY[previous_move];
            cost += options.reversal_cost * std::max(0,-dot);
        }
        if (i && options.prediction_cost) {
            const cv::Point2d d(DX[i], DY[i]);
            const double extra = d.dot(d) - 2.0*d.dot(prediction);
            cost += options.prediction_cost * std::max(0.0, extra);
        }
        for (size_t a=1;a<step.size();++a) {
            if (!step[a]) continue;
            // Penalize growth, but never reward shrinkage without image evidence.
            const double growth = 1.0 + 2.0*step[a]*key[a];
            cost += options.shape_step + options.shape_norm*std::max(0.0,growth);
        }
        return cost;
    }

    static unsigned char label(double x,double y) {
        const int bx=std::clamp(int(x)+255,0,511)/64, by=std::clamp(int(y)+255,0,511)/64;
        return static_cast<unsigned char>(by*8+bx);
    }
    void labels(Gradient& g,const cv::Mat& gx,const cv::Mat& gy) {
        for(int y=0;y<W;++y)for(int x=0;x<W;++x){
            auto a=label(gx.at<double>(y,x),gy.at<double>(y,x));
            g.labels[y*W+x]=a;
            if((x-R)*(x-R)+(y-R)*(y-R)<=R*R)++g.counts[a];
        }
        for(int n:g.counts)g.sum+=xlog[n];
    }
    static Key plus(Key k,const Key& d) {
        for(size_t i=0;i<k.size();++i)k[i]+=d[i];
        return k;
    }
    const Gradient* get(const Key& k) {
        auto it=cache.find(k);
        if(it!=cache.end()){ it->second.last_used=generation; return &it->second; }
        constexpr double c=W*0.5;
        constexpr double step=1.0/R;
        const double a=1+k[1]*step, d=1+k[2]*step, b=k[3]*step;
        const double p=k[4]*step/R,q=k[5]*step/R;
        // Reject flipped or singular patches, including a projective pole across the source.
        if(a<=0 || d<=0 || a*d-b*b<=1.e-9 || c*(std::abs(p)+std::abs(q))>=1.0)return nullptr;
        const auto turn=cv::getRotationMatrix2D(cv::Point2f(c,c),k[0],1.);
        if(k[1]==0 && k[2]==0 && k[3]==0 && k[4]==0 && k[5]==0){
            cv::warpAffine(patch,warped,turn,patch.size(),cv::INTER_LINEAR,cv::BORDER_REPLICATE);
        } else {
            const double co=turn.at<double>(0,0),si=turn.at<double>(0,1);
            const cv::Matx33d rot(co,si,0, -si,co,0, 0,0,1);
            const cv::Matx33d deform(a,b,0, b,d,0, p,q,1);
            const cv::Matx33d from(1,0,-c, 0,1,-c, 0,0,1), to(1,0,c, 0,1,c, 0,0,1);
            cv::warpPerspective(patch,warped,to*rot*deform*from,patch.size(),
                                cv::INTER_LINEAR,cv::BORDER_REPLICATE);
        }
        cv::Sobel(warped,gx,CV_64F,1,0,3);
        cv::Sobel(warped,gy,CV_64F,0,1,3);
        auto &r=cache[k];
        r.last_used=generation;
        labels(r,gx,gy);
        return &r;
    }
    void prepare() {
        // Preserve overlapping neighborhoods during eviction. Each reference
        // is rebuilt from the original patch, independent of cache history.
        ++generation;
        if(cache.size()>std::max<std::size_t>(512,8*deltas.size())){
            for(auto it=cache.begin();it!=cache.end();){
                if(generation-it->second.last_used>4)it=cache.erase(it);
                else ++it;
            }
        }
        for(size_t i=0;i<refs.size();++i)
            refs[i]=(fresh&&i==0)?&initial:get(plus(key,deltas[i]));
        if(!refs[0])throw std::logic_error("Invalid center");
    }
    template<class Count> void adjust(Count& n,int change,double& sum)const {
        sum-=xlog[n];
        n+=change;
        sum+=xlog[n];
    }
    struct Change { uint16_t pixel; uint8_t prev,next; };
    struct Changes {std::array<Change,N> items; unsigned size=0;};
    void update(const mite::Event& e,int direction,unsigned mask=511,Changes* history=nullptr) {
        const int x=e.x-pos.position.x, y=e.y-pos.position.y;
        if(std::abs(x)>R+1||std::abs(y)>R+1)return;
        const int next=e.polarity>0?2:0;
        while(mask){
            const int i=__builtin_ctz(mask);
            mask&=mask-1;
            int u=x-DX[i],v=y-DY[i];
            if(u*u+v*v>R*R)continue;
            const int pixel=(v+R)*W+(u+R);
            auto& s=*shifts[i];
            auto& n=next==2?s.positive[pixel]:s.negative[pixel];
            const int old=s.status[pixel];
            if(direction>0) {
                ++n;
                s.status[pixel]=next;
            } else if(n>0) {
                --n;
                if(old==next && !n)
                    s.status[pixel]=s.positive[pixel]?2:(s.negative[pixel]?0:1);
            }
            const int now=s.status[pixel];
            if(now==old)continue;
            adjust(s.events[old],-1,s.sum);
            adjust(s.events[now],1,s.sum);
            if(history) {
                auto& h=history[i];
                h.items[h.size++]={uint16_t(pixel),uint8_t(old*B),uint8_t(now*B)};
                continue;
            }
            for(size_t j=0;j<s.joints.size();++j){
                if(!refs[j])continue;
                const int bin=refs[j]->labels[pixel];
                auto& h=s.joints[j];
                adjust(h.counts[old*B+bin],-1,h.sum);
                adjust(h.counts[now*B+bin],1,h.sum);
            }
        }
    }
    void rebuild(unsigned mask=511) {
        for(int i=0;i<9;++i)if(mask&(1U<<i)){
            auto& s=*shifts[i];
            s.events={0,count,0};
            s.positive.fill(0);
            s.negative.fill(0);
            s.status.fill(1);
            s.sum=xlog[count];
            for(size_t j=0;j<s.joints.size();++j){
                if(!refs[j])continue;
                auto& h=s.joints[j];
                h.counts.fill(0);
                std::copy_n(refs[j]->counts.begin(),B,h.counts.begin()+B);
                h.sum=refs[j]->sum;
            }
        }
        if(refs.size()<=13) {
            for(int i=0;i<N;++i)update(buffer[(head+i)%N],1,mask);
            return;
        }
        // Compute event changes just once per translation before replaying
        // them in chronological order on each individual shape. This keeps
        // one reference and histogram hot throughout the replay.
        Changes log[9];
        for(int i=0;i<N;++i)update(buffer[(head+i)%N],1,mask,log);
        for(size_t j=0;j<refs.size();++j)if(refs[j]){
            const auto& labels=refs[j]->labels;
            for(int i=0;i<9;++i)if(mask&(1U<<i)){
                auto& h=shifts[i]->joints[j];
                auto sum=h.sum;
                for(unsigned k=0;k<log[i].size;++k) {
                    auto c=log[i].items[k];
                    int bin=labels[c.pixel];
                    adjust(h.counts[c.prev+bin],-1,sum);
                    adjust(h.counts[c.next+bin],1,sum);
                }
                h.sum=sum;
            }
        }
    }
    void translate(int move) {
        {
            // Noncentral translations store fewer hypotheses. Reassign the shared
            // shape exactly like upstream and refresh only newly exposed shapes.
            auto prior=std::move(shifts);
            unsigned pending=0;
            for(int i=0;i<9;++i) {
                int x=DX[move]+DX[i],y=DY[move]+DY[i];
                if(std::abs(x)<=1&&std::abs(y)<=1) {
                    const int prev=AT[y+1][x+1];
                    shifts[i]=std::move(prior[prev]);
                    shifts[i]->joints.resize(i==0?refs.size():1);
                }else pending|=1U<<i;
            }
            int spare=0;
            for(int i=0;i<9;++i)if(!shifts[i]){
                while(!prior[spare])++spare;
                shifts[i]=std::move(prior[spare++]);
            }
            // Rebuild only noncentral new poses. At center, preserve the old
            // shared-shape joint sum exactly and reconstruct additional shapes.
            Joint keep=shifts[0]->joints[0];
            double old_sum=shifts[0]->sum;
            rebuild(pending|1U);
            shifts[0]->joints[0]=keep;
            shifts[0]->sum=old_sum;
            return;
        }
    }
    double score(int shift,size_t j)const {
        const auto& h=*shifts[shift];
        return (h.joints[j].sum-refs[j]->sum-h.sum+xlog[count])/count;
    }
    bool valid(int i)const {
        const int x=pos.position.x+DX[i],y=pos.position.y+DY[i];
        return x>=0&&x<sensor.width&&y>=0&&y<sensor.height;
    }
public:
    PlanarTrack(const cv::Mat& image,const cv::Mat& gx,const cv::Mat& gy,
          cv::Point seed,cv::Size dims,PlanarOptions cfg):sensor(dims),options(cfg){
        pos.position=seed;
        image.convertTo(patch,CV_64F);
        for(int i=1;i<=P;++i)xlog[i]=i*std::log2(double(i));
        labels(initial,gx,gy);
        for(auto v:initial.counts)count+=v;
        deltas.push_back({});
        deltas.push_back({1});
        deltas.push_back({-1});
        if(options.interval) {
            for(int i=0;i<729;++i) {
                Key k{};
                int code=i;
                for(auto& z:k){z=code%3-1;code/=3;}
                if(std::any_of(k.begin()+1,k.end(),[](int v){return v!=0;}))
                    deltas.push_back(k);
            }
        }
        for(auto& shift:shifts)shift=std::make_unique<Shift>();
        resizeSearch(false);
    }
    const PlanarStatistics& statistics()const{return stats;}
    Key shape()const{return key;}
    const mite::TrackState& state()const{return pos;}
    bool addEvent(const mite::Event& e){
        const int64_t x=int64_t(e.x)-pos.position.x, y=int64_t(e.y)-pos.position.y;
        if(x*x+y*y>=R*R)return false;
        ++stats.local_events;
        auto old=buffer[head];
        buffer[head]=e;
        head=(head+1)%N;
        pos.timestamp=e.timestamp;
        if(filled<N) {
            if(++filled<N)return false;
            rebuild();
            return true;
        }
        const bool wide=options.interval && ++since_search>=options.interval;
        if(wide) {
            since_search=0;
            ++stats.searches;
            resizeSearch(true);
            ++stats.candidates; // unchanged
        } else {
            update(old,-1);
            update(e,1);
        }
        updatePrediction(e.timestamp);
        const auto current=score(0,0);
        double best=current+std::max(1.e-6,0.02*std::abs(current));
        int move=0;
        size_t warp=0;
        // Upstream checks pure translations first, then turn +1 and -1.
        auto consider=[&](int i,size_t j){
            if(!refs[j]||!valid(i))return;
            if(wide)++stats.candidates;
            const double value=score(i,j)-penalty(i,deltas[j],e.timestamp);
            if(value>best){best=value;move=i;warp=j;}
        };
        for(int i=1;i<9;++i)consider(i,0);
        for(size_t j=1;j<refs.size();++j)consider(0,j);
        if(wide)for(int i=1;i<9;++i)if(valid(i)){
            for(size_t j=1;j<refs.size();++j)consider(i,j);
        }
        if(move){
            if (options.prediction_cost) {
                // A center jump changes the origin, never the filter values.
                filter_time_us=e.timestamp;
                const cv::Point2d d(DX[move], DY[move]);
                lag1 -= d;
                lag2 -= d;
            }
            previous_move=move;
            previous_move_us=e.timestamp;
            pos.position+=cv::Point(DX[move],DY[move]);
        }
        if(warp){
            key=plus(key,deltas[warp]);
            stats.deformations+=warp>=3;
            stats.perspective_steps+=(deltas[warp][4]!=0 || deltas[warp][5]!=0);
            pos.rotation_degrees=key[0];
            fresh=false;
        }
        if(wide || warp) resizeSearch(false);
        else if(move) translate(move);
        return move || warp;
    }
};

PlanarTracker::PlanarTracker(const cv::Mat& image,const std::vector<cv::Point>& points,PlanarOptions options){
    if(image.empty() || image.type()!=CV_8UC1 || points.empty() || points.size()>MiteTracker::kMaxTracks)
        throw std::invalid_argument("PlanarTracker requires a grayscale image and 1 to 16 points");
    for(double cost:{options.shape_step,options.shape_norm,options.move_cost,options.reversal_cost,options.prediction_cost})
        if(!std::isfinite(cost) || cost<0)throw std::invalid_argument("Invalid search cost");
    if(options.motion_time_us<=0)throw std::invalid_argument("Motion time must be positive");
    if(options.reversal_window_us<0)throw std::invalid_argument("Negative time window");
    cv::Mat padded,gx,gy;
    cv::copyMakeBorder(image,padded,R+1,R+1,R+1,R+1,cv::BORDER_REPLICATE);
    cv::Sobel(padded,gx,CV_64F,1,0,3);
    cv::Sobel(padded,gy,CV_64F,0,1,3);
    for(const auto& p:points){
        if(!cv::Rect(cv::Point(),image.size()).contains(p))throw std::invalid_argument("Seed outside image");
        const cv::Rect box(p.x+1,p.y+1,W,W);
        tracks_.push_back(std::make_unique<PlanarTrack>(padded(box),gx(box),gy(box),p,image.size(),options));
    }
}
PlanarTracker::~PlanarTracker()=default;
const TrackState& PlanarTracker::state(size_t id)const{return tracks_.at(id)->state();}
const PlanarStatistics& PlanarTracker::statistics(size_t id)const{return tracks_.at(id)->statistics();}
std::array<int,6> PlanarTracker::shape(size_t id)const{return tracks_.at(id)->shape();}
uint64_t PlanarTracker::addEvent(const Event& e){
    uint64_t mask=0;
    for(size_t k=0;k<tracks_.size();++k)
        if(tracks_[k]->addEvent(e))mask|=uint64_t(1)<<k;
    return mask;
}
} // namespace mite
