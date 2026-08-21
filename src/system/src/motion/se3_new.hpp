#pragma once

#include <cmath>
#include <algorithm>


namespace se3_sync_online_planner
{


constexpr double PI = 3.14159265358979323846;
constexpr double DEG2RAD = PI / 180.0;
constexpr double RAD2DEG = 180.0 / PI;


// ============================================================
// Vector3
// ============================================================

struct Vector3
{
    double x{0};
    double y{0};
    double z{0};


    Vector3 operator+(const Vector3& b) const
    {
        return {x+b.x,y+b.y,z+b.z};
    }


    Vector3 operator-(const Vector3& b) const
    {
        return {x-b.x,y-b.y,z-b.z};
    }


    Vector3 operator*(double s) const
    {
        return {x*s,y*s,z*s};
    }


    Vector3& operator+=(const Vector3& b)
    {
        x+=b.x;
        y+=b.y;
        z+=b.z;
        return *this;
    }


    double norm() const
    {
        return std::sqrt(x*x+y*y+z*z);
    }


    double dot(const Vector3& b)const
    {
        return x*b.x+y*b.y+z*b.z;
    }

};




// ============================================================
// Quaternion
// ============================================================

struct Quaternion
{

    double x{0};
    double y{0};
    double z{0};
    double w{1};


    Quaternion normalized()const
    {
        double n=
            std::sqrt(
                x*x+y*y+z*z+w*w
            );

        if(n<1e-12)
            return {0,0,0,1};


        return {
            x/n,
            y/n,
            z/n,
            w/n
        };
    }



    Quaternion conjugate()const
    {
        return {-x,-y,-z,w};
    }



    Quaternion operator*(const Quaternion&q)const
    {

        return {

            w*q.x+x*q.w+y*q.z-z*q.y,

            w*q.y-x*q.z+y*q.w+z*q.x,

            w*q.z+x*q.y-y*q.x+z*q.w,

            w*q.w-x*q.x-y*q.y-z*q.z

        };

    }



    static double dot(
        const Quaternion&a,
        const Quaternion&b)
    {
        return
            a.x*b.x+
            a.y*b.y+
            a.z*b.z+
            a.w*b.w;
    }



    static Quaternion Exp(
        const Vector3&r)
    {

        double theta=r.norm();


        if(theta<1e-12)
        {
            return {
                r.x*0.5,
                r.y*0.5,
                r.z*0.5,
                1
            };
        }


        double s=
            sin(theta*0.5)/theta;


        return {

            r.x*s,
            r.y*s,
            r.z*s,
            cos(theta*0.5)

        };

    }



    static Vector3 Log(
        Quaternion target,
        Quaternion current)
    {


        target=target.normalized();
        current=current.normalized();



        if(dot(target,current)<0)
        {
            target.x=-target.x;
            target.y=-target.y;
            target.z=-target.z;
            target.w=-target.w;
        }



        Quaternion q=
            target*current.conjugate();


        q=q.normalized();



        if(q.w<0)
        {
            q.x=-q.x;
            q.y=-q.y;
            q.z=-q.z;
            q.w=-q.w;
        }



        double s=
            sqrt(
                q.x*q.x+
                q.y*q.y+
                q.z*q.z
            );


        if(s<1e-12)
        {
            return {
                2*q.x,
                2*q.y,
                2*q.z
            };
        }



        double angle=
            2*atan2(s,q.w);



        return {

            q.x/s*angle,
            q.y/s*angle,
            q.z/s*angle

        };

    }


};




// ============================================================
// Cartesian Pose
// ============================================================

struct CartesianPose
{

    double x_mm{0};
    double y_mm{0};
    double z_mm{0};


    double qx{0};
    double qy{0};
    double qz{0};
    double qw{1};



    Vector3 position()const
    {
        return {
            x_mm,
            y_mm,
            z_mm
        };
    }


    Quaternion orientation()const
    {
        return {
            qx,
            qy,
            qz,
            qw
        };
    }

};





// ============================================================
// SE3 Synchronised Planner
// ============================================================

class SE3SyncPlanner
{

public:


    struct Config
    {

        double dt = 0.008;


        // TCP limits

        double max_linear_speed =
            70.0;       // mm/s


        double max_angular_speed =
            10.0*DEG2RAD; // rad/s



        double position_tolerance =
            0.1;


        double rotation_tolerance =
            0.1*DEG2RAD;



        // progress acceleration

        double max_progress_speed =
            1.0;



        double progress_acc =
            4.0;

    };




    struct Point
    {

        CartesianPose pose;


        double linear_speed{0};

        double angular_speed{0};


        bool reached{false};

    };





    explicit SE3SyncPlanner(
        Config cfg=Config())
        :
        cfg_(cfg)
    {}





    bool reset(
        const CartesianPose& current)
    {

        current_=current;

        target_=current;


        progress_=1.0;


        initialized_=true;


        return true;
    }





    Point update(
        const CartesianPose& target,
        const CartesianPose& current)
    {


        if(!initialized_)
            reset(current);



        target_=target;



        Vector3 dp =
            target.position()
            -
            current_.position();



        double distance=
            dp.norm();




        Vector3 drot =
            Quaternion::Log(
                target.orientation(),
                current_.orientation()
            );



        double angle=
            drot.norm();




        // ------------------------------------------------
        // Calculate synchronized duration
        // ------------------------------------------------


        double Tp =
            distance /
            std::max(
                cfg_.max_linear_speed,
                1e-6
            );



        double Tr =
            angle /
            std::max(
                cfg_.max_angular_speed,
                1e-6
            );



        double total_time =
            std::max(
                Tp,
                Tr
            );


        total_time=
            std::max(
                total_time,
                cfg_.dt
            );



        // progress velocity

        double target_progress_speed =
            1.0/
            total_time;



        progress_speed_ +=
            std::clamp(
                target_progress_speed-progress_speed_,
                -cfg_.progress_acc*cfg_.dt,
                cfg_.progress_acc*cfg_.dt
            );



        progress_speed_=
            std::clamp(
                progress_speed_,
                0.0,
                cfg_.max_progress_speed
            );



        progress_ +=
            progress_speed_*
            cfg_.dt;



        if(progress_>1.0)
            progress_=1.0;



        // ------------------------------------------------
        // Generate synchronized SE3 pose
        // ------------------------------------------------


        current_.x_mm =
            current_.x_mm+
            progress_*
            (target.x_mm-current_.x_mm);



        current_.y_mm =
            current_.y_mm+
            progress_*
            (target.y_mm-current_.y_mm);



        current_.z_mm =
            current_.z_mm+
            progress_*
            (target.z_mm-current_.z_mm);



        Vector3 r =
            drot*
            progress_;



        Quaternion q =
            Quaternion::Exp(r);



        Quaternion q0 =
            current_.orientation();



        Quaternion qnew =
            q*q0;


        qnew=qnew.normalized();



        current_.qx=qnew.x;
        current_.qy=qnew.y;
        current_.qz=qnew.z;
        current_.qw=qnew.w;




        bool done =
            progress_>=1.0;



        return {

            current_,

            cfg_.max_linear_speed,

            cfg_.max_angular_speed*RAD2DEG,

            done

        };

    }





private:


    Config cfg_;


    CartesianPose current_;

    CartesianPose target_;


    double progress_{1.0};


    double progress_speed_{0};


    bool initialized_{false};


};



}