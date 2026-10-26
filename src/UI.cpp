#include "main.h"
#include "liblvgl/lvgl.h"

static lv_obj_t* tabview;

void UI_Init() {
    //make tabview obj
    tabview = lv_tabview_create(lv_screen_active());
    //make tabs, left side | width 60px
    lv_tabview_set_tab_bar_position(tabview, LV_DIR_LEFT);
    lv_tabview_set_tab_bar_size(tabview, 60);
    //add tabs
    lv_tabview_add_tab(tabview, "Auton");
    lv_tabview_add_tab(tabview, "Driver");
    lv_tabview_add_tab(tabview, "Sensors");
    lv_tabview_add_tab(tabview, "Tab 4");
    lv_tabview_add_tab(tabview, "Tab 5");
    //extract tab bar object
    lv_obj_t* bar = lv_tabview_get_tab_bar(tabview);
    //remove some* padding
    lv_obj_set_style_pad_all(bar, 0, 0);
    lv_obj_set_style_pad_gap(bar, 2, 0);
    //styling
    lv_obj_set_style_bg_color(bar, lv_color_hex(0x808080), 0);   // this color becomes the divider color
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);

}