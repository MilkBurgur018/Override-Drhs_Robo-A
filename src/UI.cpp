<<<<<<< Updated upstream
=======
#include "main.h"
#include "liblvgl/lvgl.h"

lv_obj_t* tabview;

lv_obj_t* Auton_Scene;
lv_obj_t* Driver_Scene;
lv_obj_t* Sensors_Scene;
lv_obj_t* Motors_Scene;
lv_obj_t* Events_Scene;
//Auton_Scene
static lv_obj_t * auton_buttons[6];
static lv_obj_t * auton_dialouge;
static lv_obj_t * next_btn;

lv_obj_t * btn;

//button event handlers
static void auton_btn_cb(lv_event_t * e) {
    btn = static_cast<lv_obj_t *>(lv_event_get_target(e));
    uint32_t id = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    
    // Example action: Update dialogue label text when a button is pressed
    //lv_label_set_text_fmt(auton_dialouge, "Selected: Auton Route %d", id + 1);
}

void UI_Init() {
    //make tabview obj
    tabview = lv_tabview_create(lv_screen_active());
    //make tabs, left side | width 60px
    lv_tabview_set_tab_bar_position(tabview, LV_DIR_LEFT);
    lv_tabview_set_tab_bar_size(tabview, 60);
    //add tabs
    
    Auton_Scene = lv_tabview_add_tab(tabview, "Auton");
    Driver_Scene = lv_tabview_add_tab(tabview, "Driver");
    Sensors_Scene = lv_tabview_add_tab(tabview, "Sensors");
    Motors_Scene = lv_tabview_add_tab(tabview, "Motors");
    Events_Scene = lv_tabview_add_tab(tabview, "Events");
    //extract tab bar object
    lv_obj_t* bar = lv_tabview_get_tab_bar(tabview);
    //remove some* padding
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_style_pad_gap(bar, 0, 0);
    //styling

    //figure it out later

//create the scenes
    //Auton_Scene
    //remove button padding
    lv_obj_set_scroll_dir(Auton_Scene, LV_DIR_NONE);
    lv_obj_set_style_pad_all(Auton_Scene, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_gap(Auton_Scene, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(Auton_Scene, 0, LV_PART_MAIN);

    //define the grid
    static int32_t col_dsc[] = {140, 140, 140, LV_GRID_TEMPLATE_LAST};
    static int32_t row_dsc[] = {100, 100, LV_GRID_TEMPLATE_LAST};

    // create a container for the button grid at the top
    lv_obj_t * grid_container = lv_obj_create(Auton_Scene);
    lv_obj_set_size(grid_container, 420, 200);
    lv_obj_align(grid_container, LV_ALIGN_TOP_LEFT, 0, 0);
    
    // Strip default borders/paddings from the container so buttons fit flush
    lv_obj_set_style_pad_all(grid_container, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_gap(grid_container, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(grid_container, 0, LV_PART_MAIN);
    
    // Apply grid layout
    lv_obj_set_grid_dsc_array(grid_container, col_dsc, row_dsc);

    // 2x3 grid with buttons
    for(int i = 0; i < 6; i++) {
        int col = i % 3;
        int row = i / 3;

        auton_buttons[i] = lv_button_create(grid_container);
        lv_obj_set_grid_cell(auton_buttons[i], 
                             LV_GRID_ALIGN_STRETCH, col, 1, 
                             LV_GRID_ALIGN_STRETCH, row, 1);

        // Add a text label inside each button
        lv_obj_t * btn_label = lv_label_create(auton_buttons[i]);
        lv_label_set_text_fmt(btn_label, "Auton %d", i + 1);
        lv_obj_center(btn_label);

        // Add event callback to pass the index of the clicked button
        lv_obj_add_event_cb(auton_buttons[i], auton_btn_cb, LV_EVENT_CLICKED, (void*)(uintptr_t)i);
    }

    // 3. Create the Bottom Control Bar (420x40 area remaining)
    // Create the dialogue label aligned bottom-left
    auton_dialouge = lv_label_create(Auton_Scene);
    lv_obj_set_size(auton_dialouge, 350, 40);
    lv_obj_align(auton_dialouge, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_label_set_text(auton_dialouge, "No autonomous selected.");
    
    // Optional styling to visually center the text vertically within its 40px bounding box
    lv_obj_set_style_text_align(auton_dialouge, LV_TEXT_ALIGN_LEFT, LV_PART_MAIN);

    // Create the 'Next' button occupying the remaining bottom-right 70x40 area
    next_btn = lv_button_create(Auton_Scene);
    lv_obj_set_size(next_btn, 70, 40);
    lv_obj_align(next_btn, LV_ALIGN_BOTTOM_RIGHT, 0, 0);

    // Text label inside Next button
    lv_obj_t * next_label = lv_label_create(next_btn);
    lv_label_set_text(next_label, "Next");
    lv_obj_center(next_label);
}
>>>>>>> Stashed changes
