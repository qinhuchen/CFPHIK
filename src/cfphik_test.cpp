#include <cfphik/cfphik_single6dof.h>

void solve()
{
    CFPHIK solver;
    int count=0;
    int iter_count=0;
    double elapsed_secs;
    clock_t end;
    clock_t start = clock();
    Eigen::Matrix4f end_link_pose_matrix;
    end_link_pose_matrix<< 0.334537,-0.836578,0.433846,115.803,
                            0.859996,0.459264,0.222451,620.733,
                            -0.385347,0.298688,0.873094,1287.75,
                            0,0,0,1;
    cout<<"T13G:\n"<<end_link_pose_matrix<<endl;
    if(solver.solve(solver.max_count,solver.eps,end_link_pose_matrix,iter_count))
    // if(solver.solveSelfRotation(solver.max_count,solver.eps,end_link_pose_matrix,iter_count)) //without GARR
    {
        count++;
        end = clock();
        elapsed_secs = double(end - start) / CLOCKS_PER_SEC;
        ROS_INFO("Time taken to solve: %.6f seconds", elapsed_secs);
    }
    
    end_link_pose_matrix<< 0.334537,-0.836578,0.433846,115.803,
                            0.890308,0.431483,0.145509,626.289,
                            -0.308927,0.337579,0.889159,1321.5,
                            0,0,0,1;
    start = clock();
    if(solver.solve(solver.max_count,solver.eps,end_link_pose_matrix,iter_count))
    // if(solver.solveSelfRotation(solver.max_count,solver.eps,end_link_pose_matrix,iter_count)) //without GARR
    {
        count++;
        end = clock();
        elapsed_secs = double(end - start) / CLOCKS_PER_SEC;
        ROS_INFO("Time taken to solve: %.6f seconds", elapsed_secs);
    }

    end_link_pose_matrix<< 0.371446,-0.839393,0.396796,147.207,
                            0.43259,0.534614,0.725985,593.062,
                            -0.821519,-0.0980143,0.561693,1180.27,
                            0,0,0,1;
    start = clock();
    if(solver.solve(solver.max_count,solver.eps,end_link_pose_matrix,iter_count))
    // if(solver.solveSelfRotation(solver.max_count,solver.eps,end_link_pose_matrix,iter_count)) //without GARR
    {
        count++;
        end = clock();
        elapsed_secs = double(end - start) / CLOCKS_PER_SEC;
        ROS_INFO("Time taken to solve: %.6f seconds", elapsed_secs);
    }

    end_link_pose_matrix<< 0.650537,-0.440857,0.618422,280.335,
                            0.755044,0.463247,-0.464017,593.992,
                            -0.0819174,0.768796,0.634226,1538.83,
                            0,0,0,1;
    start = clock();
    if(solver.solve(solver.max_count,solver.eps,end_link_pose_matrix,iter_count))
    // if(solver.solveSelfRotation(solver.max_count,solver.eps,end_link_pose_matrix,iter_count)) //without GARR
    {
        count++;
        end = clock();
        elapsed_secs = double(end - start) / CLOCKS_PER_SEC;
        ROS_INFO("Time taken to solve: %.6f seconds", elapsed_secs);
    }

    end_link_pose_matrix<<0.37966,  0.270347,  0.884743,  475.393,
                            0.401815,  0.813244, -0.420926,  641.243,
                            -0.833309,  0.515312,  0.200126,  1485.07,
                            0, 0, 0, 1;
    start = clock();
    if(solver.solve(solver.max_count,solver.eps,end_link_pose_matrix,iter_count))
    // if(solver.solveSelfRotation(solver.max_count,solver.eps,end_link_pose_matrix,iter_count)) //without GARR
    {
        count++;
        end = clock();
        elapsed_secs = double(end - start) / CLOCKS_PER_SEC;
        ROS_INFO("Time taken to solve: %.6f seconds", elapsed_secs);
    }
    ROS_INFO("total success count:%d",count);
}

int main(int argc, char** argv) 
{
    ros::init(argc, argv, "cfphik_test");
    solve();
    return 0; 
}