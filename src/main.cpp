#include <iostream>
#include <vector>
#include <string>
#include <thread>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <mutex>

#ifdef USE_ROS2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#endif


#ifdef _WIN32
#  define NOMINMAX  // Prevent Windows.h from defining min/max macros
#  include <windows.h>
#  include <GL/gl.h>
#  include <GL/glu.h>
#endif

#include <HD/hd.h>
#include <HD/hdDefines.h>

// Forward declare Vec3
struct Vec3;

// Global variables for visualization
std::mutex dataMutex;
Vec3* devicePositionPtr = nullptr;
Vec3* currentForcePtr = nullptr;
bool isRunning = true;
HWND hWnd = NULL;

#ifdef USE_ROS2
// ROS2 node and communication handles
rclcpp::Node::SharedPtr rosNode = nullptr;
rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr positionPub = nullptr;
rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr forcePub = nullptr;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr contactPub = nullptr;
rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enableForceSub = nullptr;
rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr stiffnessSub = nullptr;
bool forceEnabled = true;
#endif


// Mouse camera control variables
bool mouseLeftDown = false;
int lastMouseX = 0;
int lastMouseY = 0;
float cameraDistance = 250.0f;  // Distance from center (zoomed out to see entrance)
float cameraAngleX = 15.0f;     // Elevation angle (lower to see entrance)
float cameraAngleY = 180.0f;    // Azimuth angle (looking at front entrance)

// 3D Vector helper functions
struct Vec3 {
    double x, y, z;
    
    Vec3(double x = 0, double y = 0, double z = 0) : x(x), y(y), z(z) {}
    
    Vec3 operator-(const Vec3& other) const {
        return Vec3(x - other.x, y - other.y, z - other.z);
    }
    
    Vec3 operator+(const Vec3& other) const {
        return Vec3(x + other.x, y + other.y, z + other.z);
    }
    
    Vec3 operator*(double scalar) const {
        return Vec3(x * scalar, y * scalar, z * scalar);
    }
    
    double length() const {
        return std::sqrt(x * x + y * y + z * z);
    }
    
    Vec3 normalized() const {
        double len = length();
        if (len > 0.0001) {
            return Vec3(x / len, y / len, z / len);
        }
        return Vec3(0, 0, 0);
    }
};

// Tube structure for hollow intestine-like curved environment
struct Tube {
    std::vector<Vec3> centerLine; // Path of points defining the tube's curved centerline
    double innerRadius;           // Inner radius (where collision happens)
    double outerRadius;           // Outer radius (for visualization)
    double stiffness;             // Wall stiffness
    double damping;               // Damping coefficient for realistic feel
    std::string name;
    
    Tube(double innerR, double outerR, double stiff, double damp, const std::string& n)
        : innerRadius(innerR), outerRadius(outerR), 
          stiffness(stiff), damping(damp), name(n) {}
    
    // Generate a wiggling intestine-like path with a straight entrance section
    void generateIntestinePath(double totalLength, int numSegments) {
        centerLine.clear();
        
        // Add a straight entrance section before the wiggling part (makes it easier to enter)
        double entranceLength = 40.0; // 40mm straight entrance
        int entranceSegments = 8;
        double startZ = -totalLength / 2.0 - entranceLength;
        
        for (int i = 0; i < entranceSegments; i++) {
            double t = (double)i / (double)entranceSegments;
            double z = startZ + t * entranceLength;
            centerLine.push_back(Vec3(0, 0, z)); // Straight entrance aligned with Z-axis
        }
        
        // Create a wiggling path using sine waves in multiple directions
        for (int i = 0; i <= numSegments; i++) {
            double t = (double)i / (double)numSegments; // 0 to 1
            double z = -totalLength / 2.0 + t * totalLength; // Main axis along Z
            
            // Add sinusoidal wiggles in X and Y directions with different frequencies
            // Multiple sine waves create a more organic, intestine-like shape
            double x = 15.0 * sin(t * 3.14159 * 3.0) +      // Primary wave
                       8.0 * sin(t * 3.14159 * 7.0 + 1.0);  // Secondary wave
            
            double y = 12.0 * cos(t * 3.14159 * 4.0) +      // Primary wave
                       6.0 * cos(t * 3.14159 * 6.0 + 0.5);  // Secondary wave
            
            centerLine.push_back(Vec3(x, y, z));
        }
    }
    
    // Get point on centerline at parameter t (0 to 1)
    Vec3 getPointAt(double t) const {
        if (centerLine.empty()) return Vec3(0, 0, 0);
        
        t = std::max(0.0, std::min(1.0, t)); // Clamp to [0, 1]
        double indexFloat = t * (centerLine.size() - 1);
        int index = (int)indexFloat;
        double frac = indexFloat - index;
        
        if (index >= (int)centerLine.size() - 1) {
            return centerLine.back();
        }
        
        // Linear interpolation between points
        Vec3 p1 = centerLine[index];
        Vec3 p2 = centerLine[index + 1];
        return p1 + (p2 - p1) * frac;
    }
    
    // Get total arc length (approximate)
    double getLength() const {
        double length = 0.0;
        for (size_t i = 1; i < centerLine.size(); i++) {
            length += (centerLine[i] - centerLine[i-1]).length();
        }
        return length;
    }
};

// Global tube
Tube* intestineTube = nullptr;
std::string currentContact = "";

// Initialize global Vec3 pointers with actual objects
Vec3 devicePosition(0, 0, 0);
Vec3 currentForce(0, 0, 0);

// OpenGL rendering functions

// Draw wiggling hollow tube following the curved centerline
void drawTube(const Tube& tube, float r, float g, float b, float alpha) {
    if (tube.centerLine.size() < 2) return;
    
    // Enable blending for transparency
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    
    const int slices = 24;  // Circular slices around the tube
    
    // Draw tube as a series of connected cylindrical segments
    for (size_t i = 0; i < tube.centerLine.size() - 1; i++) {
        Vec3 p1 = tube.centerLine[i];
        Vec3 p2 = tube.centerLine[i + 1];
        Vec3 dir = (p2 - p1).normalized();
        double segLength = (p2 - p1).length();
        
        // Create circle of vertices at both ends of segment
        Vec3 perpVec1, perpVec2;
        
        // Find perpendicular vectors for creating circular cross-section
        if (std::abs(dir.z) < 0.9) {
            perpVec1 = Vec3(0, 0, 1);
        } else {
            perpVec1 = Vec3(1, 0, 0);
        }
        
        // Cross product to get perpendicular
        perpVec2 = Vec3(
            dir.y * perpVec1.z - dir.z * perpVec1.y,
            dir.z * perpVec1.x - dir.x * perpVec1.z,
            dir.x * perpVec1.y - dir.y * perpVec1.x
        ).normalized();
        
        perpVec1 = Vec3(
            dir.y * perpVec2.z - dir.z * perpVec2.y,
            dir.z * perpVec2.x - dir.x * perpVec2.z,
            dir.x * perpVec2.y - dir.y * perpVec2.x
        ).normalized();
        
        // Draw outer surface
        glColor4f(r, g, b, alpha);
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; j++) {
            double angle = (double)j / slices * 2.0 * 3.14159265;
            double cosA = cos(angle);
            double sinA = sin(angle);
            
            Vec3 offset = perpVec1 * cosA * tube.outerRadius + perpVec2 * sinA * tube.outerRadius;
            Vec3 normal = offset.normalized();
            
            Vec3 v1 = p1 + offset;
            Vec3 v2 = p2 + offset;
            
            glNormal3d(normal.x, normal.y, normal.z);
            glVertex3d(v1.x, v1.y, v1.z);
            glVertex3d(v2.x, v2.y, v2.z);
        }
        glEnd();
        
        // Draw inner surface (darker)
        glColor4f(r * 0.7f, g * 0.7f, b * 0.7f, alpha);
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; j++) {
            double angle = (double)j / slices * 2.0 * 3.14159265;
            double cosA = cos(angle);
            double sinA = sin(angle);
            
            Vec3 offset = perpVec1 * cosA * tube.innerRadius + perpVec2 * sinA * tube.innerRadius;
            Vec3 normal = offset.normalized() * -1.0; // Inward normal
            
            Vec3 v1 = p1 + offset;
            Vec3 v2 = p2 + offset;
            
            glNormal3d(normal.x, normal.y, normal.z);
            glVertex3d(v1.x, v1.y, v1.z);
            glVertex3d(v2.x, v2.y, v2.z);
        }
        glEnd();
    }
    
    // Draw end caps
    auto drawCap = [&](const Vec3& center, const Vec3& normal, bool flip) {
        Vec3 perpVec1, perpVec2;
        if (std::abs(normal.z) < 0.9) {
            perpVec1 = Vec3(0, 0, 1);
        } else {
            perpVec1 = Vec3(1, 0, 0);
        }
        perpVec2 = Vec3(
            normal.y * perpVec1.z - normal.z * perpVec1.y,
            normal.z * perpVec1.x - normal.x * perpVec1.z,
            normal.x * perpVec1.y - normal.y * perpVec1.x
        ).normalized();
        perpVec1 = Vec3(
            normal.y * perpVec2.z - normal.z * perpVec2.y,
            normal.z * perpVec2.x - normal.x * perpVec2.z,
            normal.x * perpVec2.y - normal.y * perpVec2.x
        ).normalized();
        
        glColor4f(r * 0.85f, g * 0.85f, b * 0.85f, alpha);
        glNormal3d(normal.x * (flip ? -1 : 1), normal.y * (flip ? -1 : 1), normal.z * (flip ? -1 : 1));
        glBegin(GL_QUAD_STRIP);
        for (int j = 0; j <= slices; j++) {
            double angle = (double)j / slices * 2.0 * 3.14159265;
            double cosA = cos(angle);
            double sinA = sin(angle);
            
            Vec3 inner = center + perpVec1 * cosA * tube.innerRadius + perpVec2 * sinA * tube.innerRadius;
            Vec3 outer = center + perpVec1 * cosA * tube.outerRadius + perpVec2 * sinA * tube.outerRadius;
            
            glVertex3d(inner.x, inner.y, inner.z);
            glVertex3d(outer.x, outer.y, outer.z);
        }
        glEnd();
    };
    
    // Front and back caps
    Vec3 frontNormal = (tube.centerLine[1] - tube.centerLine[0]).normalized();
    Vec3 backNormal = (tube.centerLine[tube.centerLine.size()-1] - tube.centerLine[tube.centerLine.size()-2]).normalized();
    
    drawCap(tube.centerLine.front(), frontNormal, true);
    drawCap(tube.centerLine.back(), backNormal, false);
    
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
}

void drawCursor(const Vec3& pos, double size) {
    glPushMatrix();
    glTranslated(pos.x, pos.y, pos.z);
    
    // Draw as a small bright sphere
    glColor3f(1.0f, 1.0f, 0.0f); // Yellow
    GLUquadric* quad = gluNewQuadric();
    gluSphere(quad, size, 10, 10);
    gluDeleteQuadric(quad);
    
    // Draw axes
    glBegin(GL_LINES);
    glColor3f(1, 0, 0); glVertex3f(0, 0, 0); glVertex3f(size*3, 0, 0);
    glColor3f(0, 1, 0); glVertex3f(0, 0, 0); glVertex3f(0, size*3, 0);
    glColor3f(0, 0, 1); glVertex3f(0, 0, 0); glVertex3f(0, 0, size*3);
    glEnd();
    
    glPopMatrix();
}

void renderScene() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();
    
    // Set up camera - orbit camera based on mouse control
    // Convert spherical coordinates to cartesian
    float radX = cameraAngleX * 3.14159265f / 180.0f;
    float radY = cameraAngleY * 3.14159265f / 180.0f;
    
    float eyeX = cameraDistance * cos(radX) * cos(radY);
    float eyeY = cameraDistance * sin(radX);
    float eyeZ = cameraDistance * cos(radX) * sin(radY);
    
    gluLookAt(eyeX, eyeY, eyeZ,  // Eye position (orbiting)
              0, 0, 0,            // Look at center of tube
              0, 1, 0);           // Up vector
    
    // Draw coordinate axes for reference
    glBegin(GL_LINES);
    glColor3f(0.5f, 0, 0); glVertex3f(0, 0, 0); glVertex3f(50, 0, 0);
    glColor3f(0, 0.5f, 0); glVertex3f(0, 0, 0); glVertex3f(0, 50, 0);
    glColor3f(0, 0, 0.5f); glVertex3f(0, 0, 0); glVertex3f(0, 0, 50);
    glEnd();
    
    // Draw entrance marker (bright ring at the front of the tube)
    if (intestineTube != nullptr && intestineTube->centerLine.size() > 0) {
        Vec3 entrancePos = intestineTube->centerLine.front();
        glDisable(GL_LIGHTING);
        glPushMatrix();
        glTranslated(entrancePos.x, entrancePos.y, entrancePos.z);
        
        // Draw a bright green ring to mark the entrance
        glColor3f(0.0f, 1.0f, 0.3f); // Bright green
        glBegin(GL_LINE_LOOP);
        for (int i = 0; i < 32; i++) {
            double angle = (double)i / 32.0 * 2.0 * 3.14159265;
            double radius = intestineTube->outerRadius * 1.2; // Slightly larger than tube
            glVertex3d(radius * cos(angle), radius * sin(angle), 0);
        }
        glEnd();
        
        // Draw "ENTRANCE" indicator with a second ring
        glColor3f(0.3f, 1.0f, 0.5f);
        glBegin(GL_LINE_LOOP);
        for (int i = 0; i < 32; i++) {
            double angle = (double)i / 32.0 * 2.0 * 3.14159265;
            double radius = intestineTube->outerRadius * 1.4;
            glVertex3d(radius * cos(angle), radius * sin(angle), -2.0);
        }
        glEnd();
        
        glPopMatrix();
        glEnable(GL_LIGHTING);
    }
    
    // Draw the intestine tube (semi-transparent pink/flesh color)
    if (intestineTube != nullptr) {
        drawTube(*intestineTube, 0.95f, 0.7f, 0.7f, 0.4f); // Pink with 40% opacity
    }
    
    // Draw haptic device cursor
    Vec3 pos, force;
    {
        std::lock_guard<std::mutex> lock(dataMutex);
        pos = devicePosition;
        force = currentForce;
    }
    drawCursor(pos, 3.0); // Smaller cursor for better visibility inside tube
    
    // Draw force vector if significant (shows haptic feedback)
    if (force.length() > 0.1) {
        glDisable(GL_LIGHTING);
        glBegin(GL_LINES);
        glColor3f(1, 0, 1); // Magenta force vector
        glVertex3f(pos.x, pos.y, pos.z);
        Vec3 forceEnd = pos + force * 5.0; // Scale for visibility
        glVertex3f(forceEnd.x, forceEnd.y, forceEnd.z);
        glEnd();
        glEnable(GL_LIGHTING);
    }
}

void initOpenGL() {
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    
    // Set up lighting
    GLfloat lightPos[] = { 100.0f, 100.0f, 100.0f, 1.0f };
    GLfloat lightAmbient[] = { 0.3f, 0.3f, 0.3f, 1.0f };
    GLfloat lightDiffuse[] = { 0.8f, 0.8f, 0.8f, 1.0f };
    
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);
    glLightfv(GL_LIGHT0, GL_AMBIENT, lightAmbient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, lightDiffuse);
    
    glClearColor(0.1f, 0.1f, 0.15f, 1.0f);
    
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(45.0, 1.333, 1.0, 1000.0);
    glMatrixMode(GL_MODELVIEW);
}

// Windows message handler
LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_CLOSE:
            isRunning = false;
            DestroyWindow(hwnd);
            break;
        case WM_DESTROY:
            PostQuitMessage(0);
            break;
        case WM_SIZE:
            {
                int width = LOWORD(lParam);
                int height = HIWORD(lParam);
                if (height == 0) height = 1;
                glViewport(0, 0, width, height);
                glMatrixMode(GL_PROJECTION);
                glLoadIdentity();
                gluPerspective(45.0, (double)width / (double)height, 1.0, 1000.0);
                glMatrixMode(GL_MODELVIEW);
            }
            break;
        case WM_LBUTTONDOWN:
            // Start camera rotation
            mouseLeftDown = true;
            lastMouseX = LOWORD(lParam);
            lastMouseY = HIWORD(lParam);
            SetCapture(hwnd);
            break;
        case WM_LBUTTONUP:
            // Stop camera rotation
            mouseLeftDown = false;
            ReleaseCapture();
            break;
        case WM_MOUSEMOVE:
            if (mouseLeftDown) {
                // Calculate mouse delta
                int currentX = LOWORD(lParam);
                int currentY = HIWORD(lParam);
                int deltaX = currentX - lastMouseX;
                int deltaY = currentY - lastMouseY;
                
                // Update camera angles (horizontal and vertical rotation)
                cameraAngleY += deltaX * 0.3f;  // Azimuth (left-right)
                cameraAngleX += deltaY * 0.3f;  // Elevation (up-down)
                
                // Clamp elevation angle to prevent flipping
                if (cameraAngleX > 89.0f) cameraAngleX = 89.0f;
                if (cameraAngleX < -89.0f) cameraAngleX = -89.0f;
                
                // Update last position
                lastMouseX = currentX;
                lastMouseY = currentY;
            }
            break;
        case WM_MOUSEWHEEL:
            {
                // Zoom in/out with mouse wheel
                int delta = GET_WHEEL_DELTA_WPARAM(wParam);
                cameraDistance -= delta * 0.1f;
                
                // Clamp distance
                if (cameraDistance < 50.0f) cameraDistance = 50.0f;
                if (cameraDistance > 500.0f) cameraDistance = 500.0f;
            }
            break;
        default:
            return DefWindowProc(hwnd, msg, wParam, lParam);
    }
    return 0;
}

bool createWindow(HINSTANCE hInstance) {
    WNDCLASSEX wc = {};
    wc.cbSize = sizeof(WNDCLASSEX);
    wc.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInstance;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.lpszClassName = "HapticVisualization";
    
    if (!RegisterClassEx(&wc)) {
        MessageBox(NULL, "Window Registration Failed!", "Error", MB_ICONERROR | MB_OK);
        return false;
    }
    
    hWnd = CreateWindowEx(
        WS_EX_APPWINDOW,
        "HapticVisualization",
        "Haptic Device - 3D Visualization",
        WS_OVERLAPPEDWINDOW | WS_VISIBLE,
        CW_USEDEFAULT, CW_USEDEFAULT,
        800, 600,
        NULL, NULL, hInstance, NULL
    );
    
    if (!hWnd) {
        MessageBox(NULL, "Window Creation Failed!", "Error", MB_ICONERROR | MB_OK);
        return false;
    }
    
    // Set up OpenGL context
    PIXELFORMATDESCRIPTOR pfd = {};
    pfd.nSize = sizeof(PIXELFORMATDESCRIPTOR);
    pfd.nVersion = 1;
    pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    pfd.iPixelType = PFD_TYPE_RGBA;
    pfd.cColorBits = 24;
    pfd.cDepthBits = 24;
    pfd.iLayerType = PFD_MAIN_PLANE;
    
    HDC hDC = GetDC(hWnd);
    int pixelFormat = ChoosePixelFormat(hDC, &pfd);
    SetPixelFormat(hDC, pixelFormat, &pfd);
    
    HGLRC hRC = wglCreateContext(hDC);
    wglMakeCurrent(hDC, hRC);
    
    initOpenGL();
    
    return true;
}

// Force calculation for curved hollow tube (collision with wiggling intestine)
Vec3 calculateTubeForce(const Vec3& position, const Tube& tube, const Vec3& velocity) {
    if (tube.centerLine.size() < 2) return Vec3(0, 0, 0);
    
    // Find the closest point on the tube's centerline
    double minDist = 1e10;
    Vec3 closestPoint;
    int closestSegment = 0;
    
    // Check each segment of the centerline
    for (size_t i = 0; i < tube.centerLine.size() - 1; i++) {
        Vec3 p1 = tube.centerLine[i];
        Vec3 p2 = tube.centerLine[i + 1];
        Vec3 segmentDir = p2 - p1;
        double segmentLength = segmentDir.length();
        
        if (segmentLength < 0.001) continue;
        
        Vec3 segmentNorm = segmentDir.normalized();
        Vec3 toPos = position - p1;
        
        // Project position onto segment
        double t = (toPos.x * segmentNorm.x + toPos.y * segmentNorm.y + toPos.z * segmentNorm.z);
        t = std::max(0.0, std::min(segmentLength, t));
        
        // Closest point on this segment
        Vec3 pointOnSegment = p1 + segmentNorm * t;
        double dist = (position - pointOnSegment).length();
        
        if (dist < minDist) {
            minDist = dist;
            closestPoint = pointOnSegment;
            closestSegment = i;
        }
    }
    
    // Vector from closest centerline point to current position (radial direction)
    Vec3 radialVec = position - closestPoint;
    double radialDist = radialVec.length();
    
    // Check if touching/penetrating the inner wall
    if (radialDist < 0.001) {
        radialDist = 0.001; // Prevent division by zero
    }
    
    if (radialDist > tube.innerRadius) {
        // Beyond inner radius - collision with wall
        double penetration = radialDist - tube.innerRadius;
        
        // Radial normal (pointing inward toward centerline)
        Vec3 normal = radialVec.normalized() * -1.0;
        
        // Soft exponential transition for realistic soft tissue feel
        // This creates a smooth, gradual force increase
        double softFactor = 1.0 - exp(-penetration * 0.3);
        
        // Spring force with soft transition (feels like pushing into soft tissue)
        Vec3 springForce = normal * (penetration * tube.stiffness * softFactor);
        
        // Very low damping for slippery feel - only damp radial motion
        Vec3 radialDir = radialVec.normalized();
        double radialVelocity = velocity.x * radialDir.x + 
                                velocity.y * radialDir.y + 
                                velocity.z * radialDir.z;
        
        // Only apply damping when pushing into wall (positive radial velocity)
        // This makes it slippery when sliding along the surface
        double dampingAmount = radialVelocity > 0 ? radialVelocity * tube.damping : radialVelocity * tube.damping * 0.2;
        Vec3 dampingForce = radialDir * (-dampingAmount);
        
        // Total force = soft spring + minimal damping
        return springForce + dampingForce;
    }
    
    // Inside the tube, no collision
    return Vec3(0, 0, 0);
}

// Function to print HDAPI errors
void printError(const std::string& context)
{
    HDErrorInfo error = hdGetError();
    if (error.errorCode != HD_SUCCESS)
    {
        std::cerr << "Error in " << context << ": "
                  << hdGetErrorString(error.errorCode)
                  << " (Code: " << error.errorCode << ")" << std::endl;
    }
}

// Static variable to store previous position for velocity calculation
static Vec3 prevPosition(0, 0, 0);
static bool firstFrame = true;

// Haptic callback function with force feedback for tube collision
HDCallbackCode HDCALLBACK hapticCallback(void *data)
{
    hdBeginFrame(hdGetCurrentDevice());
    
    // Get current position
    double position[3];
    hdGetDoublev(HD_CURRENT_POSITION, position);
    Vec3 pos(position[0], position[1], position[2]);
    
    // Calculate velocity for damping (approximate)
    Vec3 velocity(0, 0, 0);
    if (!firstFrame) {
        // Assume 1000 Hz update rate (1ms between frames)
        velocity = (pos - prevPosition) * 1000.0;
    }
    firstFrame = false;
    prevPosition = pos;
    
    // Calculate force from tube collision
    Vec3 totalForce(0, 0, 0);
    std::string contact = "";
    
    if (intestineTube != nullptr) {
        Vec3 force = calculateTubeForce(pos, *intestineTube, velocity);
        if (force.length() > 0.01) {
            totalForce = force;
            contact = intestineTube->name;
        }
    }
    
    // Update current contact
    currentContact = contact;
    
    // Update shared data for visualization
    {
        std::lock_guard<std::mutex> lock(dataMutex);
        devicePosition = pos;
        currentForce = totalForce;
    }

#ifdef USE_ROS2
    // Publish ROS2 topics from haptic callback (~1000 Hz)
    if (rosNode != nullptr && rclcpp::ok()) {
        if (positionPub != nullptr) {
            auto msg = geometry_msgs::msg::PointStamped();
            msg.header.stamp = rosNode->now();
            msg.header.frame_id = "haptic_device";
            msg.point.x = pos.x / 1000.0; // mm -> m
            msg.point.y = pos.y / 1000.0;
            msg.point.z = pos.z / 1000.0;
            positionPub->publish(msg);
        }
        if (forcePub != nullptr) {
            auto msg = geometry_msgs::msg::WrenchStamped();
            msg.header.stamp = rosNode->now();
            msg.header.frame_id = "haptic_device";
            msg.wrench.force.x = totalForce.x;
            msg.wrench.force.y = totalForce.y;
            msg.wrench.force.z = totalForce.z;
            forcePub->publish(msg);
        }
        if (contactPub != nullptr) {
            auto msg = std_msgs::msg::String();
            msg.data = contact;
            contactPub->publish(msg);
        }
        // Allow remote disable of force feedback
        if (!forceEnabled) {
            totalForce = Vec3(0, 0, 0);
        }
    }
#endif

    // Apply force to device
    double forceArray[3] = { totalForce.x, totalForce.y, totalForce.z };
    hdSetDoublev(HD_CURRENT_FORCE, forceArray);
    
    hdEndFrame(hdGetCurrentDevice());

    HDErrorInfo error = hdGetError();
    if (error.errorCode != HD_SUCCESS)
    {
        // Don't print errors from the callback to avoid flooding console
        // Just stop the callback if a serious error occurs
        return HD_CALLBACK_DONE;
    }
    
    return HD_CALLBACK_CONTINUE;
}

int main(int argc, char* argv[])
{
#ifdef USE_ROS2
    std::thread rosSpinThread;

    rclcpp::init(argc, argv);
    rosNode = rclcpp::Node::make_shared("haptic_intestine_node");

    // Publishers
    positionPub = rosNode->create_publisher<geometry_msgs::msg::PointStamped>("haptic/position", 10);
    forcePub    = rosNode->create_publisher<geometry_msgs::msg::WrenchStamped>("haptic/force", 10);
    contactPub  = rosNode->create_publisher<std_msgs::msg::String>("haptic/contact", 10);

    // Subscriber: enable / disable force feedback
    enableForceSub = rosNode->create_subscription<std_msgs::msg::Bool>(
        "haptic/enable_force", 10,
        [](const std_msgs::msg::Bool::SharedPtr msg) {
            forceEnabled = msg->data;
            RCLCPP_INFO(rosNode->get_logger(),
                "Force feedback %s", forceEnabled ? "enabled" : "disabled");
        });

    // Subscriber: dynamically set tube stiffness
    stiffnessSub = rosNode->create_subscription<std_msgs::msg::Float64>(
        "haptic/set_stiffness", 10,
        [](const std_msgs::msg::Float64::SharedPtr msg) {
            if (intestineTube != nullptr) {
                intestineTube->stiffness = msg->data;
                RCLCPP_INFO(rosNode->get_logger(),
                    "Tube stiffness set to %.4f N/mm", msg->data);
            }
        });

    RCLCPP_INFO(rosNode->get_logger(), "=== Haptic Intestine ROS2 Node started ===");
    RCLCPP_INFO(rosNode->get_logger(), "Publishing:  haptic/position | haptic/force | haptic/contact");
    RCLCPP_INFO(rosNode->get_logger(), "Subscribing: haptic/enable_force | haptic/set_stiffness");

    // Spin ROS2 in a background thread (main thread owns the Windows message loop)
    rosSpinThread = std::thread([]() { rclcpp::spin(rosNode); });
#endif

    HINSTANCE hInstance = GetModuleHandle(NULL);
    
    // Create visualization window
    if (!createWindow(hInstance)) {
        std::cerr << "Failed to create visualization window." << std::endl;
        return -1;
    }
    
    std::cout << "Visualization window created." << std::endl;
    
    HHD hHD = hdInitDevice(HD_DEFAULT_DEVICE);
    if (hHD == HD_INVALID_HANDLE)
    {
        std::cerr << "Failed to initialize haptic device." << std::endl;
        printError("hdInitDevice");
        return -1;
    }
    std::cout << "Haptic device initialized successfully." << std::endl;

    // Enable force output
    hdEnable(HD_FORCE_OUTPUT);
    printError("hdEnable(HD_FORCE_OUTPUT)");

    // Get device workspace dimensions to position tube appropriately
    double maxWorkspace[6];
    hdGetDoublev(HD_MAX_WORKSPACE_DIMENSIONS, maxWorkspace);
    std::cout << "Device workspace: " 
              << "X[" << maxWorkspace[0] << " to " << maxWorkspace[3] << "], "
              << "Y[" << maxWorkspace[1] << " to " << maxWorkspace[4] << "], "
              << "Z[" << maxWorkspace[2] << " to " << maxWorkspace[5] << "]" << std::endl;

    // Create wiggling hollow tube environment (large intestine-like)
    // Note: Coordinates are in millimeters for most haptic devices
    
    // Tube parameters:
    // - Length: ~220mm (wiggling path, approximate)
    // - Inner radius: 20mm (collision surface)
    // - Outer radius: 25mm (visual thickness)
    // - Stiffness: 0.2 N/mm (soft tissue feel)
    // - Damping: 0.003 N/(mm/s) (very low for slippery feel)
    
    intestineTube = new Tube(20.0, 25.0, 0.2, 0.003, "Soft Intestine");
    intestineTube->generateIntestinePath(200.0, 50); // 200mm nominal length, 50 segments for smooth curves
    
    std::cout << "\n=== Soft Slippery Intestine Environment Created ===" << std::endl;
    std::cout << "Tube Configuration:" << std::endl;
    std::cout << "  - Name: " << intestineTube->name << std::endl;
    std::cout << "  - Path Segments: " << intestineTube->centerLine.size() << std::endl;
    std::cout << "  - Approximate Length: " << intestineTube->getLength() << " mm" << std::endl;
    std::cout << "  - Inner Radius: " << intestineTube->innerRadius << " mm" << std::endl;
    std::cout << "  - Outer Radius: " << intestineTube->outerRadius << " mm" << std::endl;
    std::cout << "  - Wall Stiffness: " << intestineTube->stiffness << " N/mm (SOFT)" << std::endl;
    std::cout << "  - Damping: " << intestineTube->damping << " N/(mm/s) (SLIPPERY)" << std::endl;
    std::cout << "\nRealistic Human Intestine Feel:" << std::endl;
    std::cout << "  - Soft, yielding tissue (not hard)" << std::endl;
    std::cout << "  - Slippery surface (low friction)" << std::endl;
    std::cout << "  - Smooth force transitions" << std::endl;
    std::cout << "  - Straight entrance section for easy entry" << std::endl;
    std::cout << "\nCAMERA VIEW: Positioned to show entrance from outside" << std::endl;
    std::cout << "ENTRANCE: Marked with bright green rings" << std::endl;
    std::cout << "\nMove the stylus to the entrance and navigate inside!" << std::endl;
    std::cout << "You will feel SOFT resistance when touching the inner wall." << std::endl;
    std::cout << "Use mouse to rotate view and see the curves." << std::endl;
    std::cout << "====================================================\n" << std::endl;

    // Start the scheduler
    hdStartScheduler();
    printError("hdStartScheduler");

    // Schedule the callback
    HDCallbackCode hapticCallbackHandle = hdScheduleAsynchronous(hapticCallback, 0, HD_DEFAULT_SCHEDULER_PRIORITY);

    std::cout << "Force feedback enabled! Move the stylus inside the tube." << std::endl;
    std::cout << "The 3D visualization shows the semi-transparent tube and your stylus position.\n" << std::endl;
    std::cout << "Touch the inner wall to feel haptic resistance.\n" << std::endl;
    std::cout << "Close the window to quit.\n" << std::endl;
    
    // Main rendering loop
    HDC hDC = GetDC(hWnd);
    MSG msg;
    auto lastDiagnostic = std::chrono::high_resolution_clock::now();
    int frameCount = 0;
    
    while (isRunning)
    {
        // Process Windows messages
        while (PeekMessage(&msg, NULL, 0, 0, PM_REMOVE))
        {
            if (msg.message == WM_QUIT) {
                isRunning = false;
            }
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }
        
        if (isRunning) {
            // Render the scene
            renderScene();
            SwapBuffers(hDC);
            
            // Print diagnostic every 1 second (60 frames at 60fps)
            frameCount++;
            auto now = std::chrono::high_resolution_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - lastDiagnostic).count();
            
            if (elapsed >= 1 && frameCount > 0) {
                Vec3 pos, force;
                {
                    std::lock_guard<std::mutex> lock(dataMutex);
                    pos = devicePosition;
                    force = currentForce;
                }
                std::cout << "[Device Update] Pos: (" << pos.x << ", " << pos.y << ", " << pos.z 
                         << ") mm, Force: " << force.length() << " N, Contact: " << currentContact << std::endl;
                lastDiagnostic = now;
            }
            
            // Small sleep to prevent maxing out CPU
            std::this_thread::sleep_for(std::chrono::milliseconds(16)); // ~60 FPS
        }
    }

    // Stop the scheduler
    hdStopScheduler();
    hdUnschedule(hapticCallbackHandle);

    // Disable the device
    hdDisableDevice(hHD);
    std::cout << "\n\nHaptic device disabled." << std::endl;
    
    // Clean up
    if (intestineTube != nullptr) {
        delete intestineTube;
        intestineTube = nullptr;
    }

#ifdef USE_ROS2
    if (rosNode != nullptr) {
        RCLCPP_INFO(rosNode->get_logger(), "Shutting down ROS2 node");
        rclcpp::shutdown();
        if (rosSpinThread.joinable()) {
            rosSpinThread.join();
        }
    }
#endif

    return 0;
}
